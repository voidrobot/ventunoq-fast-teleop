#include "teleop_detection/vk_preprocess_engine.hpp"
#include "teleop_detection/vk_preprocess_spv.hpp"

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace teleop_detection
{

namespace
{

constexpr std::size_t kMaxCachedDmaBufs = 32;

struct PushConsts
{
  std::int32_t src_w;
  std::int32_t src_h;
  std::int32_t src_stride_bytes;
  std::int32_t dst_w;
  std::int32_t dst_h;
  std::int32_t layout_mode;
  std::int32_t dst_float_offset;
  float inv_m00;
  float inv_m01;
  float inv_m02;
  float inv_m10;
  float inv_m11;
  float inv_m12;
  float mean0;
  float mean1;
  float mean2;
  float scale0;
  float scale1;
  float scale2;
  std::int32_t src_channels;
  float border_value;
};
static_assert(sizeof(PushConsts) == 84, "PushConsts must match GLSL layout");
static_assert(offsetof(PushConsts, src_channels) == 76, "src_channels offset must match GLSL");
static_assert(offsetof(PushConsts, border_value) == 80, "border_value offset must match GLSL");

void check_vk(VkResult res, const char * msg)
{
  if (res != VK_SUCCESS) {
    std::ostringstream oss;
    oss << "VkPreprocessEngine: " << msg << " failed (VkResult=" << static_cast<int>(res) << ")";
    throw std::runtime_error(oss.str());
  }
}

std::size_t align_up(std::size_t v, std::size_t a)
{
  return (v + a - 1) & ~(a - 1);
}

constexpr std::uint64_t kFenceTimeoutNs = 1000000000ULL;  // 1 s

std::pair<std::uint64_t, std::uint64_t> get_fd_id(int fd)
{
  struct stat st {};
  if (::fstat(fd, &st) != 0) {
    throw std::runtime_error("VkPreprocessEngine: fstat(dmabuf_fd) failed");
  }
  return {static_cast<std::uint64_t>(st.st_dev), static_cast<std::uint64_t>(st.st_ino)};
}

PushConsts make_push(const VkWarpJob & j)
{
  PushConsts pc{};
  pc.src_w = j.src_w;
  pc.src_h = j.src_h;
  pc.src_stride_bytes = j.src_stride_bytes;
  pc.dst_w = j.dst_w;
  pc.dst_h = j.dst_h;
  pc.layout_mode = static_cast<std::int32_t>(j.layout);
  pc.dst_float_offset = j.dst_float_offset;
  pc.inv_m00 = j.inv_m00;
  pc.inv_m01 = j.inv_m01;
  pc.inv_m02 = j.inv_m02;
  pc.inv_m10 = j.inv_m10;
  pc.inv_m11 = j.inv_m11;
  pc.inv_m12 = j.inv_m12;
  pc.mean0 = j.mean[0];
  pc.mean1 = j.mean[1];
  pc.mean2 = j.mean[2];
  pc.scale0 = j.scale[0];
  pc.scale1 = j.scale[1];
  pc.scale2 = j.scale[2];
  pc.src_channels = j.src_channels;
  pc.border_value = j.border_value;
  return pc;
}

}  // namespace

VkPreprocessEngine::VkPreprocessEngine(std::size_t max_output_floats)
try {
  VkApplicationInfo app_info{};
  app_info.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
  app_info.pApplicationName = "teleop_detection_vk_preprocess";
  app_info.applicationVersion = VK_MAKE_VERSION(1, 0, 0);
  app_info.apiVersion = VK_API_VERSION_1_3;

  VkInstanceCreateInfo ici{};
  ici.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
  ici.pApplicationInfo = &app_info;
  check_vk(vkCreateInstance(&ici, nullptr, &instance_), "vkCreateInstance");

  uint32_t dev_count = 0;
  check_vk(vkEnumeratePhysicalDevices(instance_, &dev_count, nullptr), "vkEnumeratePhysicalDevices");
  if (dev_count == 0) {
    throw std::runtime_error("VkPreprocessEngine: no Vulkan physical device found");
  }
  std::vector<VkPhysicalDevice> devs(dev_count);
  check_vk(vkEnumeratePhysicalDevices(instance_, &dev_count, devs.data()), "vkEnumeratePhysicalDevices");
  phys_device_ = devs[0];

  // Find compute queue family
  uint32_t qf_count = 0;
  vkGetPhysicalDeviceQueueFamilyProperties(phys_device_, &qf_count, nullptr);
  std::vector<VkQueueFamilyProperties> qfs(qf_count);
  vkGetPhysicalDeviceQueueFamilyProperties(phys_device_, &qf_count, qfs.data());
  bool found_q = false;
  for (uint32_t i = 0; i < qf_count; ++i) {
    if (qfs[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
      queue_family_ = i;
      found_q = true;
      break;
    }
  }
  if (!found_q) {
    throw std::runtime_error("VkPreprocessEngine: no Vulkan compute queue family found");
  }

  // Check DMA-BUF external memory extensions
  uint32_t ext_count = 0;
  vkEnumerateDeviceExtensionProperties(phys_device_, nullptr, &ext_count, nullptr);
  std::vector<VkExtensionProperties> exts(ext_count);
  vkEnumerateDeviceExtensionProperties(phys_device_, nullptr, &ext_count, exts.data());
  auto has_ext = [&](const char * name) {
    for (const auto & e : exts) {
      if (std::strcmp(e.extensionName, name) == 0) {
        return true;
      }
    }
    return false;
  };
  std::vector<const char *> enabled_exts;
  if (has_ext(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME) &&
    has_ext(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME))
  {
    enabled_exts.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
    enabled_exts.push_back(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
    dmabuf_supported_ = true;
  }

  const float q_prio = 1.0f;
  VkDeviceQueueCreateInfo dqci{};
  dqci.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
  dqci.queueFamilyIndex = queue_family_;
  dqci.queueCount = 1;
  dqci.pQueuePriorities = &q_prio;

  VkDeviceCreateInfo dci{};
  dci.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
  dci.queueCreateInfoCount = 1;
  dci.pQueueCreateInfos = &dqci;
  dci.enabledExtensionCount = static_cast<uint32_t>(enabled_exts.size());
  dci.ppEnabledExtensionNames = enabled_exts.data();
  check_vk(vkCreateDevice(phys_device_, &dci, nullptr, &device_), "vkCreateDevice");
  vkGetDeviceQueue(device_, queue_family_, 0, &queue_);

  if (dmabuf_supported_) {
    pfn_get_mem_fd_props_ = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
      vkGetDeviceProcAddr(device_, "vkGetMemoryFdPropertiesKHR"));
    if (!pfn_get_mem_fd_props_) {
      dmabuf_supported_ = false;
    }
  }

  // Descriptor set layout: binding 0 = SrcBuffer (RO), binding 1 = DstBuffer (WO)
  VkDescriptorSetLayoutBinding bindings[2]{};
  bindings[0].binding = 0;
  bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  bindings[0].descriptorCount = 1;
  bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
  bindings[1].binding = 1;
  bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  bindings[1].descriptorCount = 1;
  bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;

  VkDescriptorSetLayoutCreateInfo dslci{};
  dslci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
  dslci.bindingCount = 2;
  dslci.pBindings = bindings;
  check_vk(
    vkCreateDescriptorSetLayout(device_, &dslci, nullptr, &desc_set_layout_),
    "vkCreateDescriptorSetLayout");

  VkPushConstantRange pcr{};
  pcr.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
  pcr.offset = 0;
  pcr.size = sizeof(PushConsts);

  VkPipelineLayoutCreateInfo plci{};
  plci.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
  plci.setLayoutCount = 1;
  plci.pSetLayouts = &desc_set_layout_;
  plci.pushConstantRangeCount = 1;
  plci.pPushConstantRanges = &pcr;
  check_vk(
    vkCreatePipelineLayout(device_, &plci, nullptr, &pipeline_layout_),
    "vkCreatePipelineLayout");

  VkShaderModuleCreateInfo smci{};
  smci.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
  smci.codeSize = spv::warp_affine_norm_bytes;
  smci.pCode = spv::warp_affine_norm_words;
  VkShaderModule shader_mod = VK_NULL_HANDLE;
  check_vk(vkCreateShaderModule(device_, &smci, nullptr, &shader_mod), "vkCreateShaderModule");

  VkComputePipelineCreateInfo cpci{};
  cpci.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
  cpci.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
  cpci.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
  cpci.stage.module = shader_mod;
  cpci.stage.pName = "main";
  cpci.layout = pipeline_layout_;
  VkResult pipe_res = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &cpci, nullptr, &pipeline_);
  vkDestroyShaderModule(device_, shader_mod, nullptr);
  check_vk(pipe_res, "vkCreateComputePipelines");

  // Descriptor pool supporting cached DMA-BUF sets
  VkDescriptorPoolSize pool_size{};
  pool_size.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  pool_size.descriptorCount = static_cast<uint32_t>(kMaxCachedDmaBufs * 2 + 4);

  VkDescriptorPoolCreateInfo dpci{};
  dpci.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
  dpci.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
  dpci.maxSets = static_cast<uint32_t>(kMaxCachedDmaBufs + 2);
  dpci.poolSizeCount = 1;
  dpci.pPoolSizes = &pool_size;
  check_vk(vkCreateDescriptorPool(device_, &dpci, nullptr, &desc_pool_), "vkCreateDescriptorPool");

  // Command pool, command buffer, fence
  VkCommandPoolCreateInfo cmd_pci{};
  cmd_pci.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
  cmd_pci.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
  cmd_pci.queueFamilyIndex = queue_family_;
  check_vk(vkCreateCommandPool(device_, &cmd_pci, nullptr, &cmd_pool_), "vkCreateCommandPool");

  VkCommandBufferAllocateInfo cbai{};
  cbai.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
  cbai.commandPool = cmd_pool_;
  cbai.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
  cbai.commandBufferCount = 1;
  check_vk(vkAllocateCommandBuffers(device_, &cbai, &cmd_buf_), "vkAllocateCommandBuffers");

  VkFenceCreateInfo fci{};
  fci.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
  check_vk(vkCreateFence(device_, &fci, nullptr, &fence_), "vkCreateFence");

  // Allocate pre-mapped host-visible (prefer CACHED for fast CPU readback) output buffer
  out_bytes_ = align_up(max_output_floats * sizeof(float), 4096);
  VkBufferCreateInfo bci{};
  bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
  bci.size = out_bytes_;
  bci.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
  bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  check_vk(vkCreateBuffer(device_, &bci, nullptr, &out_buffer_), "vkCreateBuffer(out)");

  VkMemoryRequirements req{};
  vkGetBufferMemoryRequirements(device_, out_buffer_, &req);

  VkPhysicalDeviceMemoryProperties mprops{};
  vkGetPhysicalDeviceMemoryProperties(phys_device_, &mprops);
  uint32_t mem_idx = UINT32_MAX;
  // Prefer HOST_VISIBLE | HOST_CACHED | HOST_COHERENT, then HOST_VISIBLE | HOST_CACHED, then HOST_VISIBLE | HOST_COHERENT
  const VkMemoryPropertyFlags prefs[3] = {
    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT,
    VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT,
  };
  for (auto p : prefs) {
    for (uint32_t i = 0; i < mprops.memoryTypeCount; ++i) {
      if ((req.memoryTypeBits & (1u << i)) && ((mprops.memoryTypes[i].propertyFlags & p) == p)) {
        mem_idx = i;
        out_is_coherent_ = (mprops.memoryTypes[i].propertyFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
        break;
      }
    }
    if (mem_idx != UINT32_MAX) {
      break;
    }
  }
  if (mem_idx == UINT32_MAX) {
    mem_idx = find_memory_type(
      req.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT,
      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
    out_is_coherent_ = (mprops.memoryTypes[mem_idx].propertyFlags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
  }

  VkMemoryAllocateInfo mai{};
  mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
  mai.allocationSize = req.size;
  mai.memoryTypeIndex = mem_idx;
  check_vk(vkAllocateMemory(device_, &mai, nullptr, &out_memory_), "vkAllocateMemory(out)");
  check_vk(vkBindBufferMemory(device_, out_buffer_, out_memory_, 0), "vkBindBufferMemory(out)");
  check_vk(vkMapMemory(device_, out_memory_, 0, VK_WHOLE_SIZE, 0, &out_mapped_), "vkMapMemory(out)");
} catch (...) {
  cleanup();
  throw;
}

VkPreprocessEngine::~VkPreprocessEngine()
{
  cleanup();
}

void VkPreprocessEngine::cleanup() noexcept
{
  if (device_ != VK_NULL_HANDLE) {
    vkDeviceWaitIdle(device_);
    clear_dmabuf_cache();
    if (out_mapped_ && out_memory_ != VK_NULL_HANDLE) {
      vkUnmapMemory(device_, out_memory_);
      out_mapped_ = nullptr;
    }
    if (out_buffer_ != VK_NULL_HANDLE) {
      vkDestroyBuffer(device_, out_buffer_, nullptr);
    }
    if (out_memory_ != VK_NULL_HANDLE) {
      vkFreeMemory(device_, out_memory_, nullptr);
    }
    if (fence_ != VK_NULL_HANDLE) {
      vkDestroyFence(device_, fence_, nullptr);
    }
    if (cmd_pool_ != VK_NULL_HANDLE) {
      vkDestroyCommandPool(device_, cmd_pool_, nullptr);
    }
    if (desc_pool_ != VK_NULL_HANDLE) {
      vkDestroyDescriptorPool(device_, desc_pool_, nullptr);
    }
    if (pipeline_ != VK_NULL_HANDLE) {
      vkDestroyPipeline(device_, pipeline_, nullptr);
    }
    if (pipeline_layout_ != VK_NULL_HANDLE) {
      vkDestroyPipelineLayout(device_, pipeline_layout_, nullptr);
    }
    if (desc_set_layout_ != VK_NULL_HANDLE) {
      vkDestroyDescriptorSetLayout(device_, desc_set_layout_, nullptr);
    }
    vkDestroyDevice(device_, nullptr);
  }
  if (instance_ != VK_NULL_HANDLE) {
    vkDestroyInstance(instance_, nullptr);
  }
}

uint32_t VkPreprocessEngine::find_memory_type(
  uint32_t type_bits,
  VkMemoryPropertyFlags required_flags,
  VkMemoryPropertyFlags preferred_flags) const
{
  VkPhysicalDeviceMemoryProperties props{};
  vkGetPhysicalDeviceMemoryProperties(phys_device_, &props);
  const VkMemoryPropertyFlags ideal_flags = required_flags | preferred_flags;
  if (preferred_flags != 0) {
    for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
      if ((type_bits & (1u << i)) &&
        ((props.memoryTypes[i].propertyFlags & ideal_flags) == ideal_flags))
      {
        return i;
      }
    }
  }
  for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
    if ((type_bits & (1u << i)) &&
      ((props.memoryTypes[i].propertyFlags & required_flags) == required_flags))
    {
      return i;
    }
  }
  throw std::runtime_error("VkPreprocessEngine: no suitable Vulkan memory type");
}

void VkPreprocessEngine::release_imported(ImportedDmaBuf & entry) noexcept
{
  if (entry.desc_set != VK_NULL_HANDLE) {
    vkFreeDescriptorSets(device_, desc_pool_, 1, &entry.desc_set);
    entry.desc_set = VK_NULL_HANDLE;
  }
  if (entry.buffer != VK_NULL_HANDLE) {
    vkDestroyBuffer(device_, entry.buffer, nullptr);
    entry.buffer = VK_NULL_HANDLE;
  }
  if (entry.memory != VK_NULL_HANDLE) {
    vkFreeMemory(device_, entry.memory, nullptr);
    entry.memory = VK_NULL_HANDLE;
  }
}

void VkPreprocessEngine::clear_dmabuf_cache() noexcept
{
  for (auto & kv : dmabuf_cache_) {
    release_imported(kv.second);
  }
  dmabuf_cache_.clear();
}

bool VkPreprocessEngine::validate_job(
  const VkWarpJob & job, std::size_t src_buf_size) const noexcept
{
  if (job.src_w <= 0 || job.src_h <= 0 || job.dst_w <= 0 || job.dst_h <= 0) {
    return false;
  }
  if (job.src_channels != 1 && job.src_channels != 3) {
    return false;
  }
  const std::size_t min_stride =
    static_cast<std::size_t>(job.src_w) * static_cast<std::size_t>(job.src_channels);
  if (job.src_stride_bytes < 0 || static_cast<std::size_t>(job.src_stride_bytes) < min_stride) {
    return false;
  }
  const std::size_t req_src_bytes =
    static_cast<std::size_t>(job.src_h - 1) * static_cast<std::size_t>(job.src_stride_bytes) +
    min_stride;
  if (req_src_bytes > src_buf_size) {
    return false;
  }
  if (job.dst_float_offset < 0) {
    return false;
  }
  const std::size_t dst_floats =
    static_cast<std::size_t>(job.dst_w) * static_cast<std::size_t>(job.dst_h) * 3u;
  const std::size_t max_floats = static_cast<std::size_t>(out_bytes_) / sizeof(float);
  if (static_cast<std::size_t>(job.dst_float_offset) > max_floats ||
    dst_floats > max_floats - static_cast<std::size_t>(job.dst_float_offset))
  {
    return false;
  }
  return true;
}

VkPreprocessEngine::BoundDmaBuf VkPreprocessEngine::get_or_import_dmabuf(
  int fd, std::size_t size)
{
  if (fd < 0 || size == 0) {
    throw std::runtime_error("VkPreprocessEngine: invalid dmabuf fd or zero size");
  }
  const auto [dev, ino] = get_fd_id(fd);
  auto it = dmabuf_cache_.find(fd);
  if (it != dmabuf_cache_.end()) {
    if (it->second.dev == dev && it->second.inode == ino && it->second.size >= size) {
      return {it->second.desc_set, it->second.size};
    }
    release_imported(it->second);
    dmabuf_cache_.erase(it);
  }
  if (dmabuf_cache_.size() >= kMaxCachedDmaBufs) {
    clear_dmabuf_cache();
  }

  ImportedDmaBuf entry{};
  entry.dev = dev;
  entry.inode = ino;
  entry.size = align_up(size, 4096);

  struct EntryGuard
  {
    VkPreprocessEngine * self;
    ImportedDmaBuf * entry;
    bool active{true};
    ~EntryGuard()
    {
      if (active) {
        self->release_imported(*entry);
      }
    }
  } guard{this, &entry, true};

  VkExternalMemoryBufferCreateInfo ext_bci{};
  ext_bci.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
  ext_bci.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;

  VkBufferCreateInfo bci{};
  bci.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
  bci.pNext = &ext_bci;
  bci.size = entry.size;
  bci.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
  bci.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
  check_vk(vkCreateBuffer(device_, &bci, nullptr, &entry.buffer), "vkCreateBuffer(dmabuf)");

  VkMemoryRequirements req{};
  vkGetBufferMemoryRequirements(device_, entry.buffer, &req);

  VkMemoryFdPropertiesKHR fd_props{};
  fd_props.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
  check_vk(
    pfn_get_mem_fd_props_(
      device_, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT, fd, &fd_props),
    "vkGetMemoryFdPropertiesKHR");

  const uint32_t valid_bits = req.memoryTypeBits & fd_props.memoryTypeBits;
  if (valid_bits == 0) {
    throw std::runtime_error("VkPreprocessEngine: no compatible Vulkan memory type for DMA-BUF");
  }
  const uint32_t mem_idx = find_memory_type(
    valid_bits, 0, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

  const int dup_fd = ::dup(fd);
  if (dup_fd < 0) {
    throw std::runtime_error("VkPreprocessEngine: dup(dmabuf_fd) failed");
  }

  VkImportMemoryFdInfoKHR import_info{};
  import_info.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
  import_info.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
  import_info.fd = dup_fd;

  VkMemoryAllocateInfo mai{};
  mai.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
  mai.pNext = &import_info;
  mai.allocationSize = std::max<VkDeviceSize>(req.size, entry.size);
  mai.memoryTypeIndex = mem_idx;
  const VkResult alloc_res = vkAllocateMemory(device_, &mai, nullptr, &entry.memory);
  if (alloc_res != VK_SUCCESS) {
    ::close(dup_fd);
    check_vk(alloc_res, "vkAllocateMemory(import dmabuf)");
  }
  check_vk(vkBindBufferMemory(device_, entry.buffer, entry.memory, 0), "vkBindBufferMemory(dmabuf)");

  VkDescriptorSetAllocateInfo dsai{};
  dsai.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
  dsai.descriptorPool = desc_pool_;
  dsai.descriptorSetCount = 1;
  dsai.pSetLayouts = &desc_set_layout_;
  check_vk(vkAllocateDescriptorSets(device_, &dsai, &entry.desc_set), "vkAllocateDescriptorSets");

  VkDescriptorBufferInfo src_bi{entry.buffer, 0, entry.size};
  VkDescriptorBufferInfo dst_bi{out_buffer_, 0, out_bytes_};
  VkWriteDescriptorSet writes[2]{};
  writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
  writes[0].dstSet = entry.desc_set;
  writes[0].dstBinding = 0;
  writes[0].descriptorCount = 1;
  writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[0].pBufferInfo = &src_bi;
  writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
  writes[1].dstSet = entry.desc_set;
  writes[1].dstBinding = 1;
  writes[1].descriptorCount = 1;
  writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
  writes[1].pBufferInfo = &dst_bi;
  vkUpdateDescriptorSets(device_, 2, writes, 0, nullptr);

  auto [inserted, _] = dmabuf_cache_.emplace(fd, entry);
  guard.active = false;
  return {inserted->second.desc_set, inserted->second.size};
}

const float * VkPreprocessEngine::submit_jobs(
  const VkWarpJob * jobs, const VkDescriptorSet * sets, int count)
{
  check_vk(vkResetFences(device_, 1, &fence_), "vkResetFences");
  check_vk(vkResetCommandBuffer(cmd_buf_, 0), "vkResetCommandBuffer");

  VkCommandBufferBeginInfo cbbi{};
  cbbi.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
  cbbi.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
  check_vk(vkBeginCommandBuffer(cmd_buf_, &cbbi), "vkBeginCommandBuffer");

  vkCmdBindPipeline(cmd_buf_, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_);
  for (int i = 0; i < count; ++i) {
    const PushConsts pc = make_push(jobs[i]);
    vkCmdBindDescriptorSets(
      cmd_buf_, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout_, 0, 1, &sets[i], 0, nullptr);
    vkCmdPushConstants(
      cmd_buf_, pipeline_layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(PushConsts), &pc);
    vkCmdDispatch(
      cmd_buf_,
      static_cast<uint32_t>((jobs[i].dst_w + 15) / 16),
      static_cast<uint32_t>((jobs[i].dst_h + 15) / 16),
      1);
  }

  check_vk(vkEndCommandBuffer(cmd_buf_), "vkEndCommandBuffer");

  VkSubmitInfo si{};
  si.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
  si.commandBufferCount = 1;
  si.pCommandBuffers = &cmd_buf_;
  check_vk(vkQueueSubmit(queue_, 1, &si, fence_), "vkQueueSubmit");
  check_vk(vkWaitForFences(device_, 1, &fence_, VK_TRUE, kFenceTimeoutNs), "vkWaitForFences");

  if (!out_is_coherent_) {
    VkMappedMemoryRange mmr{};
    mmr.sType = VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE;
    mmr.memory = out_memory_;
    mmr.offset = 0;
    mmr.size = VK_WHOLE_SIZE;
    check_vk(vkInvalidateMappedMemoryRanges(device_, 1, &mmr), "vkInvalidateMappedMemoryRanges");
  }
  return output_data();
}

const float * VkPreprocessEngine::run_single(const VkWarpJob & job)
{
  if (!dmabuf_supported_ || job.dmabuf_fd < 0 || job.dmabuf_size == 0) {
    return nullptr;
  }
  const BoundDmaBuf src = get_or_import_dmabuf(job.dmabuf_fd, job.dmabuf_size);
  if (!validate_job(job, src.size)) {
    return nullptr;
  }
  return submit_jobs(&job, &src.desc_set, 1);
}

const float * VkPreprocessEngine::run_batch2(const VkWarpJob & job0, const VkWarpJob & job1)
{
  if (!dmabuf_supported_ || job0.dmabuf_fd < 0 || job1.dmabuf_fd < 0 ||
    job0.dmabuf_size == 0 || job1.dmabuf_size == 0)
  {
    return nullptr;
  }
  // Ensure capacity for both entries before importing so the second import cannot evict the first.
  if (dmabuf_cache_.size() + 2 > kMaxCachedDmaBufs) {
    clear_dmabuf_cache();
  }
  BoundDmaBuf src0{};
  BoundDmaBuf src1{};
  if (job0.dmabuf_fd == job1.dmabuf_fd) {
    src0 = get_or_import_dmabuf(job0.dmabuf_fd, std::max(job0.dmabuf_size, job1.dmabuf_size));
    src1 = src0;
  } else {
    src0 = get_or_import_dmabuf(job0.dmabuf_fd, job0.dmabuf_size);
    src1 = get_or_import_dmabuf(job1.dmabuf_fd, job1.dmabuf_size);
  }
  if (!validate_job(job0, src0.size) || !validate_job(job1, src1.size)) {
    return nullptr;
  }
  const VkWarpJob jobs[2] = {job0, job1};
  const VkDescriptorSet sets[2] = {src0.desc_set, src1.desc_set};
  return submit_jobs(jobs, sets, 2);
}

}  // namespace teleop_detection

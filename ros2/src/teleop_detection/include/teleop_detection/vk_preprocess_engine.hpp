#ifndef TELEOP_DETECTION__VK_PREPROCESS_ENGINE_HPP_
#define TELEOP_DETECTION__VK_PREPROCESS_ENGINE_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>

#include <vulkan/vulkan.h>

namespace teleop_detection
{

enum class VkLayoutMode : std::int32_t
{
  HwcRgb = 0,
  NchwRgb = 1,
  NchwBgr = 2,
};

struct VkWarpJob
{
  int dmabuf_fd{-1};
  std::size_t dmabuf_size{0};
  int src_w{0};
  int src_h{0};
  int src_stride_bytes{0};
  int dst_w{0};
  int dst_h{0};
  VkLayoutMode layout{VkLayoutMode::HwcRgb};
  int dst_float_offset{0};
  // Inverse affine matrix mapping (dst_x, dst_y) -> (src_x, src_y)
  float inv_m00{1.0f};
  float inv_m01{0.0f};
  float inv_m02{0.0f};
  float inv_m10{0.0f};
  float inv_m11{1.0f};
  float inv_m12{0.0f};
  float mean[3]{0.0f, 0.0f, 0.0f};
  float scale[3]{1.0f / 255.0f, 1.0f / 255.0f, 1.0f / 255.0f};
  int src_channels{3};
  float border_value{0.0f};
};

/**
 * Adreno 623 Vulkan 1.3 Compute preprocessing engine with cached Linux DMA-BUF import.
 * Executes bilinear warpAffine + RGB/BGR normalization directly from imported DMA-BUF fd
 * into a pre-mapped host-visible float32 output buffer (single command buffer for batch=2).
 */
class VkPreprocessEngine
{
public:
  explicit VkPreprocessEngine(std::size_t max_output_floats = 512 * 1024);
  ~VkPreprocessEngine();

  VkPreprocessEngine(const VkPreprocessEngine &) = delete;
  VkPreprocessEngine & operator=(const VkPreprocessEngine &) = delete;

  bool is_dmabuf_supported() const noexcept { return dmabuf_supported_; }

  // Execute 1 warp+normalize job directly from DMA-BUF fd; returns mapped float* output.
  const float * run_single(const VkWarpJob & job);

  // Execute 2 warp+normalize jobs (e.g. stereo left + right) in a SINGLE Vulkan submission.
  const float * run_batch2(const VkWarpJob & job0, const VkWarpJob & job1);

  float * output_data() noexcept { return static_cast<float *>(out_mapped_); }
  const float * output_data() const noexcept { return static_cast<const float *>(out_mapped_); }

private:
  struct ImportedDmaBuf
  {
    std::uint64_t dev{0};
    std::uint64_t inode{0};
    std::size_t size{0};
    VkBuffer buffer{VK_NULL_HANDLE};
    VkDeviceMemory memory{VK_NULL_HANDLE};
    VkDescriptorSet desc_set{VK_NULL_HANDLE};
  };

  struct BoundDmaBuf
  {
    VkDescriptorSet desc_set{VK_NULL_HANDLE};
    std::size_t size{0};
  };

  uint32_t find_memory_type(
    uint32_t type_bits,
    VkMemoryPropertyFlags required_flags,
    VkMemoryPropertyFlags preferred_flags = 0) const;
  BoundDmaBuf get_or_import_dmabuf(int fd, std::size_t size);
  bool validate_job(const VkWarpJob & job, std::size_t src_buf_size) const noexcept;
  const float * submit_jobs(
    const VkWarpJob * jobs, const VkDescriptorSet * sets, int count);
  void release_imported(ImportedDmaBuf & entry) noexcept;
  void clear_dmabuf_cache() noexcept;
  void cleanup() noexcept;

  VkInstance instance_{VK_NULL_HANDLE};
  VkPhysicalDevice phys_device_{VK_NULL_HANDLE};
  VkDevice device_{VK_NULL_HANDLE};
  uint32_t queue_family_{0};
  VkQueue queue_{VK_NULL_HANDLE};

  PFN_vkGetMemoryFdPropertiesKHR pfn_get_mem_fd_props_{nullptr};
  bool dmabuf_supported_{false};

  VkDescriptorSetLayout desc_set_layout_{VK_NULL_HANDLE};
  VkPipelineLayout pipeline_layout_{VK_NULL_HANDLE};
  VkPipeline pipeline_{VK_NULL_HANDLE};
  VkDescriptorPool desc_pool_{VK_NULL_HANDLE};
  VkCommandPool cmd_pool_{VK_NULL_HANDLE};
  VkCommandBuffer cmd_buf_{VK_NULL_HANDLE};
  VkFence fence_{VK_NULL_HANDLE};

  VkBuffer out_buffer_{VK_NULL_HANDLE};
  VkDeviceMemory out_memory_{VK_NULL_HANDLE};
  VkDeviceSize out_bytes_{0};
  void * out_mapped_{nullptr};
  bool out_is_coherent_{true};

  std::unordered_map<int, ImportedDmaBuf> dmabuf_cache_;
};

}  // namespace teleop_detection

#endif  // TELEOP_DETECTION__VK_PREPROCESS_ENGINE_HPP_

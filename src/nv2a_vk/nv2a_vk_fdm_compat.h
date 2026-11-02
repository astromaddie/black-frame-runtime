/* VK_EXT_fragment_density_map_offset revision 1 declarations for the Frame's
 * older distribution headers. Values and ABI from Khronos Vulkan-Headers
 * include/vulkan/vulkan_core.h; all declarations disappear with newer headers. */
#ifndef NV2A_VK_FDM_COMPAT_H
#define NV2A_VK_FDM_COMPAT_H
#include <vulkan/vulkan.h>
#ifndef VK_EXT_fragment_density_map_offset
#define VK_EXT_FRAGMENT_DENSITY_MAP_OFFSET_EXTENSION_NAME "VK_EXT_fragment_density_map_offset"
#define VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_OFFSET_FEATURES_EXT ((VkStructureType)1000425000)
#define VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FRAGMENT_DENSITY_MAP_OFFSET_PROPERTIES_EXT ((VkStructureType)1000425001)
#define VK_STRUCTURE_TYPE_RENDER_PASS_FRAGMENT_DENSITY_MAP_OFFSET_END_INFO_EXT ((VkStructureType)1000425002)
#define VK_STRUCTURE_TYPE_RENDERING_END_INFO_EXT ((VkStructureType)1000619003)
#define VK_IMAGE_CREATE_FRAGMENT_DENSITY_MAP_OFFSET_BIT_EXT ((VkImageCreateFlagBits)0x00008000)
typedef struct {
    VkStructureType sType; void *pNext; VkBool32 fragmentDensityMapOffset;
} VkPhysicalDeviceFragmentDensityMapOffsetFeaturesEXT;
typedef struct {
    VkStructureType sType; void *pNext; VkExtent2D fragmentDensityOffsetGranularity;
} VkPhysicalDeviceFragmentDensityMapOffsetPropertiesEXT;
typedef struct {
    VkStructureType sType; const void *pNext;
    uint32_t fragmentDensityOffsetCount; const VkOffset2D *pFragmentDensityOffsets;
} VkRenderPassFragmentDensityMapOffsetEndInfoEXT;
typedef struct {
    VkStructureType sType; const void *pNext;
} VkRenderingEndInfoEXT;
typedef void (VKAPI_PTR *PFN_vkCmdEndRendering2EXT)(VkCommandBuffer, const VkRenderingEndInfoEXT *);
#endif
#endif

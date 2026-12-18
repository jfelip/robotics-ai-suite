/*
 * Copyright (c) 2026 Intel Corporation
 * SPDX-License-Identifier: Apache-2.0
 *
 * Vulkan implicit compatibility layer for SAPIEN 3 (svulkan2) on Intel ANV.
 *
 * Fixes two svulkan2 assumptions that break on Intel integrated/discrete GPUs:
 * 1. svulkan2 enables VkPhysicalDeviceShaderClockFeaturesKHR.shaderDeviceClock
 *    whenever VK_KHR_ray_tracing_pipeline is advertised. Intel ANV advertises
 *    VK_KHR_shader_clock (for shaderSubgroupClock) with shaderDeviceClock=FALSE,
 *    causing vkCreateDevice to fail with VK_ERROR_FEATURE_NOT_PRESENT. On
 *    physical devices lacking shaderDeviceClock, this layer hides
 *    VK_KHR_ray_tracing_pipeline and VK_KHR_shader_clock so svulkan2 takes its
 *    rasterization-only path.
 * 2. svulkan2 reads back HOST_VISIBLE|HOST_CACHED staging buffers without
 *    calling vkInvalidateMappedMemoryRanges. Intel ANV exposes a non-coherent
 *    HOST_VISIBLE|HOST_CACHED memory type, causing stale CPU cache reads on
 *    camera depth/color readback. This layer tracks buffer bindings on
 *    non-coherent HOST_VISIBLE memory, records GPU-to-buffer copy destination
 *    ranges per command buffer and queue submission, and invalidates only
 *    those completed readback ranges after the corresponding GPU wait
 *    completes (or when the memory is subsequently mapped).
 *
 * Both workarounds are conditional on the physical device's reported features
 * and memory types, so GPUs with shaderDeviceClock=TRUE and coherent staging
 * memory (such as NVIDIA) pass through unaffected.
 */

#include <pthread.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

typedef int32_t VkResult;
typedef uint32_t VkBool32;
typedef uint32_t VkFlags;
typedef uint64_t VkDeviceSize;
typedef void *VkInstance;
typedef void *VkPhysicalDevice;
typedef void *VkDevice;
typedef void *VkQueue;
typedef void *VkCommandBuffer;
typedef void *VkFence;
typedef void *VkDeviceMemory;
typedef uint64_t VkBuffer;
typedef uint64_t VkImage;
typedef uint64_t VkCommandPool;
typedef void (*PFN_vkVoidFunction)(void);
typedef PFN_vkVoidFunction (*PFN_vkGetInstanceProcAddr)(VkInstance, const char *);
typedef PFN_vkVoidFunction (*PFN_vkGetDeviceProcAddr)(VkDevice, const char *);

#define VK_SUCCESS 0
#define VK_INCOMPLETE 5
#define VK_ERROR_OUT_OF_HOST_MEMORY (-1)
#define VK_ERROR_INITIALIZATION_FAILED (-3)
#define VK_WHOLE_SIZE (~0ULL)

#define VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE 6
#define VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO 47
#define VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO 48
#define VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2 1000059000
#define VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_CLOCK_FEATURES_KHR 1000181000
#define VK_PROPS_NON_COHERENT_ATOM_SIZE_OFFSET 792
#define VK_PROPS_BUFFER_SIZE 1024

#define VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT 0x00000002u
#define VK_MEMORY_PROPERTY_HOST_COHERENT_BIT 0x00000004u

typedef struct {
    char extensionName[256];
    uint32_t specVersion;
} VkExtensionProperties;

typedef struct {
    uint32_t propertyFlags;
    uint32_t heapIndex;
} VkMemoryType;

typedef struct {
    uint64_t size;
    uint32_t flags;
} VkMemoryHeap;

typedef struct {
    uint32_t memoryTypeCount;
    VkMemoryType memoryTypes[32];
    uint32_t memoryHeapCount;
    VkMemoryHeap memoryHeaps[16];
} VkPhysicalDeviceMemoryProperties;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkDeviceSize allocationSize;
    uint32_t memoryTypeIndex;
} VkMemoryAllocateInfo;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkDeviceMemory memory;
    VkDeviceSize offset;
    VkDeviceSize size;
} VkMappedMemoryRange;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkFlags flags;
    VkDeviceSize size;
    VkFlags usage;
    int32_t sharingMode;
    uint32_t queueFamilyIndexCount;
    const uint32_t *pQueueFamilyIndices;
} VkBufferCreateInfo;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkFlags flags;
    int32_t imageType;
    int32_t format;
} VkImageCreateInfo;

typedef struct {
    VkDeviceSize bufferOffset;
    uint32_t bufferRowLength;
    uint32_t bufferImageHeight;
    uint32_t aspectMask;
    uint32_t mipLevel;
    uint32_t baseArrayLayer;
    uint32_t layerCount;
    int32_t imageOffset[3];
    uint32_t imageExtent[3];
} VkBufferImageCopy;

typedef struct {
    VkDeviceSize srcOffset;
    VkDeviceSize dstOffset;
    VkDeviceSize size;
} VkBufferCopy;

typedef struct {
    uint32_t sType;
    const void *pNext;
    uint32_t waitSemaphoreCount;
    const void *pWaitSemaphores;
    const uint32_t *pWaitDstStageMask;
    uint32_t commandBufferCount;
    const VkCommandBuffer *pCommandBuffers;
    uint32_t signalSemaphoreCount;
    const void *pSignalSemaphores;
} VkSubmitInfo;

typedef struct {
    uint32_t sType;
    void *pNext;
    VkBool32 shaderSubgroupClock;
    VkBool32 shaderDeviceClock;
} VkPhysicalDeviceShaderClockFeaturesKHR;

typedef struct {
    uint32_t sType;
    void *pNext;
    VkBool32 features[55];
} VkPhysicalDeviceFeatures2;

typedef struct VkLayerInstanceLink {
    struct VkLayerInstanceLink *pNext;
    PFN_vkGetInstanceProcAddr pfnNextGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr pfnNextGetDeviceProcAddr;
} VkLayerInstanceLink;

typedef struct {
    uint32_t sType;
    const void *pNext;
    int function;
    union {
        VkLayerInstanceLink *pLayerInfo;
    } u;
} VkLayerInstanceCreateInfo;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkFlags flags;
    const void *pApplicationInfo;
    uint32_t enabledLayerCount;
    const char *const *ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char *const *ppEnabledExtensionNames;
} VkInstanceCreateInfo;

typedef struct VkLayerDeviceLink {
    struct VkLayerDeviceLink *pNext;
    PFN_vkGetInstanceProcAddr pfnNextGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr pfnNextGetDeviceProcAddr;
} VkLayerDeviceLink;

typedef struct {
    uint32_t sType;
    const void *pNext;
    int function;
    union {
        VkLayerDeviceLink *pLayerInfo;
    } u;
} VkLayerDeviceCreateInfo;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkFlags flags;
    uint32_t queueCreateInfoCount;
    const void *pQueueCreateInfos;
    uint32_t enabledLayerCount;
    const char *const *ppEnabledLayerNames;
    uint32_t enabledExtensionCount;
    const char *const *ppEnabledExtensionNames;
    const void *pEnabledFeatures;
} VkDeviceCreateInfo;

typedef struct {
    int sType;
    void *pNext;
    uint32_t loaderLayerInterfaceVersion;
    PFN_vkGetInstanceProcAddr pfnGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr pfnGetDeviceProcAddr;
    void *pfnGetPhysicalDeviceProcAddr;
} VkNegotiateLayerInterface;

typedef struct {
    uint32_t sType;
    const void *pNext;
    VkBuffer buffer;
    VkDeviceMemory memory;
    VkDeviceSize memoryOffset;
} VkBindBufferMemoryInfo;

typedef VkResult (*PFN_vkCreateInstance)(const VkInstanceCreateInfo *, const void *, VkInstance *);
typedef void (*PFN_vkDestroyInstance)(VkInstance, const void *);
typedef VkResult (*PFN_vkEnumerateDeviceExtensionProperties)(VkPhysicalDevice, const char *, uint32_t *, VkExtensionProperties *);
typedef void (*PFN_vkGetPhysicalDeviceProperties)(VkPhysicalDevice, void *);
typedef void (*PFN_vkGetPhysicalDeviceFeatures2)(VkPhysicalDevice, VkPhysicalDeviceFeatures2 *);
typedef void (*PFN_vkGetPhysicalDeviceMemoryProperties)(VkPhysicalDevice, VkPhysicalDeviceMemoryProperties *);
typedef VkResult (*PFN_vkCreateDevice)(VkPhysicalDevice, const VkDeviceCreateInfo *, const void *, VkDevice *);
typedef void (*PFN_vkDestroyDevice)(VkDevice, const void *);
typedef void (*PFN_vkGetDeviceQueue)(VkDevice, uint32_t, uint32_t, VkQueue *);
typedef void (*PFN_vkGetDeviceQueue2)(VkDevice, const void *, VkQueue *);
typedef VkResult (*PFN_vkAllocateMemory)(VkDevice, const VkMemoryAllocateInfo *, const void *, VkDeviceMemory *);
typedef void (*PFN_vkFreeMemory)(VkDevice, VkDeviceMemory, const void *);
typedef VkResult (*PFN_vkMapMemory)(VkDevice, VkDeviceMemory, VkDeviceSize, VkDeviceSize, VkFlags, void **);
typedef void (*PFN_vkUnmapMemory)(VkDevice, VkDeviceMemory);
typedef VkResult (*PFN_vkInvalidateMappedMemoryRanges)(VkDevice, uint32_t, const VkMappedMemoryRange *);
typedef VkResult (*PFN_vkCreateBuffer)(VkDevice, const VkBufferCreateInfo *, const void *, VkBuffer *);
typedef VkResult (*PFN_vkBindBufferMemory)(VkDevice, VkBuffer, VkDeviceMemory, VkDeviceSize);
typedef VkResult (*PFN_vkBindBufferMemory2)(VkDevice, uint32_t, const VkBindBufferMemoryInfo *);
typedef void (*PFN_vkDestroyBuffer)(VkDevice, VkBuffer, const void *);
typedef VkResult (*PFN_vkCreateImage)(VkDevice, const VkImageCreateInfo *, const void *, VkImage *);
typedef void (*PFN_vkDestroyImage)(VkDevice, VkImage, const void *);
typedef VkResult (*PFN_vkBeginCommandBuffer)(VkCommandBuffer, const void *);
typedef VkResult (*PFN_vkResetCommandBuffer)(VkCommandBuffer, VkFlags);
typedef void (*PFN_vkFreeCommandBuffers)(VkDevice, VkCommandPool, uint32_t, const VkCommandBuffer *);
typedef void (*PFN_vkCmdCopyImageToBuffer)(VkCommandBuffer, VkImage, int32_t, VkBuffer, uint32_t, const VkBufferImageCopy *);
typedef void (*PFN_vkCmdCopyBuffer)(VkCommandBuffer, VkBuffer, VkBuffer, uint32_t, const VkBufferCopy *);
typedef VkResult (*PFN_vkQueueSubmit)(VkQueue, uint32_t, const VkSubmitInfo *, VkFence);
typedef VkResult (*PFN_vkWaitForFences)(VkDevice, uint32_t, const VkFence *, VkBool32, uint64_t);
typedef VkResult (*PFN_vkGetFenceStatus)(VkDevice, VkFence);
typedef VkResult (*PFN_vkQueueWaitIdle)(VkQueue);
typedef VkResult (*PFN_vkDeviceWaitIdle)(VkDevice);

#define MAX_INSTANCES 32
#define MAX_DEVICES 16
#define MAX_TRACKED 2048
#define MAX_BUFFERS 4096
#define MAX_IMAGES 4096
#define MAX_CMD_BUFS 256
#define MAX_QUEUES 64

typedef struct {
    void *dispatch_key;
    VkInstance instance;
    PFN_vkGetInstanceProcAddr next_gipa;
    PFN_vkDestroyInstance next_destroy_instance;
    PFN_vkEnumerateDeviceExtensionProperties next_enum_dev_ext;
    PFN_vkGetPhysicalDeviceProperties next_get_props;
    PFN_vkGetPhysicalDeviceFeatures2 next_get_features2;
    PFN_vkGetPhysicalDeviceMemoryProperties next_get_mem_props;
} InstanceState;

typedef struct {
    VkDeviceMemory mem;
    VkDeviceSize offset;
    VkDeviceSize size;
} MemRange;

typedef struct {
    MemRange *items;
    size_t count;
    size_t cap;
} RangeVec;

typedef struct {
    VkDeviceMemory mem;
    VkDeviceSize alloc_size;
    VkDeviceSize mapped_start;
    VkDeviceSize mapped_size;
    int mapped;
    RangeVec completed_ranges;
} TrackedMem;

typedef struct {
    VkBuffer buffer;
    VkDeviceMemory mem;
    VkDeviceSize mem_offset;
    VkDeviceSize size;
} BufferBinding;

typedef struct {
    VkImage image;
    int32_t format;
} ImageInfo;

typedef struct {
    VkCommandBuffer cmd;
    RangeVec ranges;
} CmdBufRecord;

typedef struct {
    uint64_t submit_id;
    VkQueue queue;
    VkFence fence;
    RangeVec ranges;
} PendingSubmit;

typedef struct {
    void *dispatch_key;
    VkDevice device;
    uint32_t noncoherent_mask;
    VkDeviceSize non_coherent_atom_size;
    uint64_t next_submit_id;
    PFN_vkGetDeviceProcAddr next_gdpa;
    PFN_vkDestroyDevice next_destroy_device;
    PFN_vkGetDeviceQueue next_get_device_queue;
    PFN_vkGetDeviceQueue2 next_get_device_queue2;
    PFN_vkAllocateMemory next_alloc_mem;
    PFN_vkFreeMemory next_free_mem;
    PFN_vkMapMemory next_map_mem;
    PFN_vkUnmapMemory next_unmap_mem;
    PFN_vkInvalidateMappedMemoryRanges next_invalidate;
    PFN_vkCreateBuffer next_create_buf;
    PFN_vkBindBufferMemory next_bind_buf_mem;
    PFN_vkBindBufferMemory2 next_bind_buf_mem2;
    PFN_vkBindBufferMemory2 next_bind_buf_mem2_khr;
    PFN_vkDestroyBuffer next_destroy_buf;
    PFN_vkCreateImage next_create_img;
    PFN_vkDestroyImage next_destroy_img;
    PFN_vkBeginCommandBuffer next_begin_cmd;
    PFN_vkResetCommandBuffer next_reset_cmd;
    PFN_vkFreeCommandBuffers next_free_cmds;
    PFN_vkCmdCopyImageToBuffer next_cmd_copy_img_to_buf;
    PFN_vkCmdCopyBuffer next_cmd_copy_buf;
    PFN_vkQueueSubmit next_queue_submit;
    PFN_vkWaitForFences next_wait_fences;
    PFN_vkGetFenceStatus next_get_fence_status;
    PFN_vkQueueWaitIdle next_queue_wait_idle;
    PFN_vkDeviceWaitIdle next_device_wait_idle;
    TrackedMem tracked[MAX_TRACKED];
    int tracked_count;
    BufferBinding buffers[MAX_BUFFERS];
    int buffer_count;
    ImageInfo images[MAX_IMAGES];
    int image_count;
    CmdBufRecord cmd_bufs[MAX_CMD_BUFS];
    int cmd_buf_count;
    PendingSubmit *pending_submits;
    size_t pending_submit_count;
    size_t pending_submit_cap;
    VkQueue queues[MAX_QUEUES];
    int queue_count;
} DeviceState;

static InstanceState g_instances[MAX_INSTANCES];
static DeviceState g_devices[MAX_DEVICES];
static pthread_mutex_t g_mu = PTHREAD_MUTEX_INITIALIZER;

static inline void *dispatch_key(void *handle) {
    return handle ? *(void **)handle : NULL;
}

static InstanceState *find_instance_locked(void *handle) {
    void *key = dispatch_key(handle);
    if (!key) return NULL;
    for (int i = 0; i < MAX_INSTANCES; i++) {
        if (g_instances[i].dispatch_key == key) {
            return &g_instances[i];
        }
    }
    return NULL;
}

static DeviceState *find_device_by_key_locked(void *handle) {
    void *key = dispatch_key(handle);
    if (!key) return NULL;
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (g_devices[i].dispatch_key == key) {
            return &g_devices[i];
        }
    }
    return NULL;
}

static DeviceState *find_device_locked(VkDevice dev) {
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (g_devices[i].device == dev && dev != NULL) {
            return &g_devices[i];
        }
    }
    return NULL;
}

static DeviceState *find_device_by_queue_locked(VkQueue q) {
    for (int i = 0; i < MAX_DEVICES; i++) {
        if (g_devices[i].device == NULL) continue;
        for (int j = 0; j < g_devices[i].queue_count; j++) {
            if (g_devices[i].queues[j] == q) {
                return &g_devices[i];
            }
        }
    }
    return NULL;
}

static int device_lacks_shader_device_clock(
    VkPhysicalDevice phys, PFN_vkGetPhysicalDeviceFeatures2 get_features2) {
    if (!get_features2) {
        return 0;
    }
    VkPhysicalDeviceShaderClockFeaturesKHR sc;
    memset(&sc, 0, sizeof(sc));
    sc.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_SHADER_CLOCK_FEATURES_KHR;

    VkPhysicalDeviceFeatures2 f2;
    memset(&f2, 0, sizeof(f2));
    f2.sType = VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2;
    f2.pNext = &sc;

    get_features2(phys, &f2);
    return sc.shaderDeviceClock == 0;
}

static int is_hidden_ext(const char *name) {
    return strcmp(name, "VK_KHR_ray_tracing_pipeline") == 0 ||
           strcmp(name, "VK_KHR_shader_clock") == 0;
}

static VkResult layer_EnumerateDeviceExtensionProperties(
    VkPhysicalDevice phys, const char *pLayerName,
    uint32_t *pPropertyCount, VkExtensionProperties *pProperties) {
    PFN_vkEnumerateDeviceExtensionProperties enum_ext = NULL;
    PFN_vkGetPhysicalDeviceFeatures2 get_features2 = NULL;
    pthread_mutex_lock(&g_mu);
    InstanceState *ist = find_instance_locked(phys);
    if (ist) {
        enum_ext = ist->next_enum_dev_ext;
        get_features2 = ist->next_get_features2;
    }
    pthread_mutex_unlock(&g_mu);
    if (!enum_ext) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }

    if (pLayerName != NULL || !device_lacks_shader_device_clock(phys, get_features2)) {
        return enum_ext(phys, pLayerName, pPropertyCount, pProperties);
    }

    uint32_t count = 0;
    VkResult res = enum_ext(phys, NULL, &count, NULL);
    if (res != VK_SUCCESS) {
        return res;
    }
    VkExtensionProperties *all = malloc(sizeof(VkExtensionProperties) * (count ? count : 1));
    if (!all) {
        return VK_ERROR_OUT_OF_HOST_MEMORY;
    }
    res = enum_ext(phys, NULL, &count, all);
    if (res != VK_SUCCESS) {
        free(all);
        return res;
    }

    uint32_t out = 0;
    for (uint32_t i = 0; i < count; i++) {
        if (is_hidden_ext(all[i].extensionName)) {
            continue;
        }
        if (pProperties && out < *pPropertyCount) {
            pProperties[out] = all[i];
        }
        out++;
    }
    free(all);

    if (!pProperties) {
        *pPropertyCount = out;
        return VK_SUCCESS;
    }
    if (*pPropertyCount < out) {
        return VK_INCOMPLETE;
    }
    *pPropertyCount = out;
    return VK_SUCCESS;
}

static void compute_aligned_map_range(
    VkDeviceSize alloc_size, VkDeviceSize off, VkDeviceSize sz, VkDeviceSize atom_size,
    VkDeviceSize *out_start, VkDeviceSize *out_size) {
    VkDeviceSize atom = atom_size ? atom_size : 1;
    VkDeviceSize start = (off / atom) * atom;
    *out_start = start;
    if (sz == VK_WHOLE_SIZE || off >= alloc_size || sz >= alloc_size - off) {
        *out_size = VK_WHOLE_SIZE;
        return;
    }
    VkDeviceSize end = off + sz;
    VkDeviceSize raw_len = end - start;
    VkDeviceSize rem = alloc_size - start;
    if (atom > 1 && raw_len <= rem - (atom - 1)) {
        VkDeviceSize aligned = ((raw_len + atom - 1) / atom) * atom;
        *out_size = (aligned >= rem) ? VK_WHOLE_SIZE : aligned;
    } else {
        *out_size = VK_WHOLE_SIZE;
    }
}

static void range_vec_free(RangeVec *v) {
    free(v->items);
    v->items = NULL;
    v->count = 0;
    v->cap = 0;
}

static void range_vec_push(RangeVec *v, VkDeviceMemory mem, VkDeviceSize off, VkDeviceSize sz) {
    if (v->count == v->cap) {
        size_t new_cap = v->cap ? v->cap * 2 : 16;
        MemRange *grown = realloc(v->items, new_cap * sizeof(MemRange));
        if (!grown) return;
        v->items = grown;
        v->cap = new_cap;
    }
    v->items[v->count].mem = mem;
    v->items[v->count].offset = off;
    v->items[v->count].size = sz;
    v->count++;
}

static void range_vec_remove_mem(RangeVec *v, VkDeviceMemory mem) {
    for (size_t i = v->count; i > 0; i--) {
        if (v->items[i - 1].mem == mem) {
            v->items[i - 1] = v->items[--v->count];
        }
    }
}

static uint32_t format_texel_bytes(int32_t fmt, uint32_t aspect_mask) {
    if (fmt == 129 || fmt == 130) {
        if (aspect_mask == 0x4u) return 1; /* VK_IMAGE_ASPECT_STENCIL_BIT */
        if (aspect_mask == 0x2u) return 4; /* VK_IMAGE_ASPECT_DEPTH_BIT */
        return 0;
    }
    if ((fmt >= 9 && fmt <= 15) || fmt == 127) return 1;
    if ((fmt >= 2 && fmt <= 8) || (fmt >= 16 && fmt <= 22) ||
        (fmt >= 70 && fmt <= 76) || fmt == 124) return 2;
    if (fmt >= 23 && fmt <= 36) return 3;
    if ((fmt >= 37 && fmt <= 69) || (fmt >= 77 && fmt <= 83) ||
        (fmt >= 98 && fmt <= 100) || fmt == 122 || fmt == 123 ||
        fmt == 125 || fmt == 126) return 4;
    if (fmt >= 84 && fmt <= 90) return 6;
    if ((fmt >= 91 && fmt <= 97) || (fmt >= 101 && fmt <= 103) ||
        (fmt >= 110 && fmt <= 112)) return 8;
    if (fmt >= 104 && fmt <= 106) return 12;
    if ((fmt >= 107 && fmt <= 109) || (fmt >= 113 && fmt <= 115)) return 16;
    if (fmt >= 116 && fmt <= 118) return 24;
    if (fmt >= 119 && fmt <= 121) return 32;
    return 0;
}

static void invalidate_subrange_and_retain_locked(
    DeviceState *st, VkDevice dev, TrackedMem *tm,
    VkDeviceSize off, VkDeviceSize sz, RangeVec *unconsumed_out) {
    VkDeviceSize req_end = (sz == VK_WHOLE_SIZE || off >= tm->alloc_size || sz >= tm->alloc_size - off)
        ? tm->alloc_size
        : (off + sz);
    if (off >= req_end) return;

    if (!tm->mapped) {
        if (unconsumed_out) range_vec_push(unconsumed_out, tm->mem, off, req_end - off);
        return;
    }

    VkDeviceSize atom = st->non_coherent_atom_size ? st->non_coherent_atom_size : 1;
    VkDeviceSize mapped_start = tm->mapped_start;
    VkDeviceSize mapped_end = (tm->mapped_size == VK_WHOLE_SIZE)
        ? tm->alloc_size
        : (mapped_start + tm->mapped_size);
    if (mapped_end > tm->alloc_size) mapped_end = tm->alloc_size;

    /* Retain any portion of [off, req_end) outside the currently mapped window. */
    if (unconsumed_out) {
        if (off < mapped_start) {
            VkDeviceSize left_end = req_end < mapped_start ? req_end : mapped_start;
            if (left_end > off) {
                range_vec_push(unconsumed_out, tm->mem, off, left_end - off);
            }
        }
        if (req_end > mapped_end) {
            VkDeviceSize right_start = off > mapped_end ? off : mapped_end;
            if (req_end > right_start) {
                range_vec_push(unconsumed_out, tm->mem, right_start, req_end - right_start);
            }
        }
    }

    if (!st->next_invalidate) return;

    VkDeviceSize inter_start = off > mapped_start ? off : mapped_start;
    VkDeviceSize inter_end = req_end < mapped_end ? req_end : mapped_end;
    if (inter_start >= inter_end) return;

    VkDeviceSize aligned_start = (inter_start / atom) * atom;
    if (aligned_start < mapped_start) aligned_start = mapped_start;

    VkDeviceSize raw_len = inter_end - aligned_start;
    VkDeviceSize max_len = mapped_end - aligned_start;
    VkDeviceSize range_size;
    if (atom > 1 && raw_len <= max_len - (atom - 1)) {
        VkDeviceSize aligned_len = ((raw_len + atom - 1) / atom) * atom;
        if (aligned_len >= max_len) {
            range_size = (mapped_end == tm->alloc_size) ? VK_WHOLE_SIZE : max_len;
        } else {
            range_size = aligned_len;
        }
    } else {
        range_size = (mapped_end == tm->alloc_size) ? VK_WHOLE_SIZE : max_len;
    }

    VkMappedMemoryRange r = {
        VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE, NULL, tm->mem, aligned_start, range_size};
    st->next_invalidate(dev, 1, &r);
}

static void complete_readback_range_locked(
    DeviceState *st, VkDevice dev, VkDeviceMemory mem, VkDeviceSize off, VkDeviceSize sz) {
    for (int i = 0; i < st->tracked_count; i++) {
        TrackedMem *tm = &st->tracked[i];
        if (tm->mem != mem) continue;
        invalidate_subrange_and_retain_locked(st, dev, tm, off, sz, &tm->completed_ranges);
        return;
    }
}

static void complete_submission_locked(DeviceState *st, VkDevice dev, size_t idx) {
    PendingSubmit sub = st->pending_submits[idx];
    st->pending_submits[idx] = st->pending_submits[--st->pending_submit_count];
    for (size_t r = 0; r < sub.ranges.count; r++) {
        complete_readback_range_locked(
            st, dev, sub.ranges.items[r].mem, sub.ranges.items[r].offset, sub.ranges.items[r].size);
    }
    range_vec_free(&sub.ranges);
}

static void complete_submits_for_fence_locked(DeviceState *st, VkDevice dev, VkFence fence) {
    if (!fence) return;
    VkQueue signaled_queue = NULL;
    uint64_t max_submit_id = 0;
    for (size_t i = 0; i < st->pending_submit_count; i++) {
        if (st->pending_submits[i].fence == fence) {
            signaled_queue = st->pending_submits[i].queue;
            if (st->pending_submits[i].submit_id > max_submit_id) {
                max_submit_id = st->pending_submits[i].submit_id;
            }
        }
    }
    if (!signaled_queue) return;
    for (size_t i = st->pending_submit_count; i > 0; i--) {
        if (st->pending_submits[i - 1].queue == signaled_queue &&
            st->pending_submits[i - 1].submit_id <= max_submit_id) {
            complete_submission_locked(st, dev, i - 1);
        }
    }
}

static void complete_submits_for_queue_locked(DeviceState *st, VkDevice dev, VkQueue queue) {
    for (size_t i = st->pending_submit_count; i > 0; i--) {
        if (st->pending_submits[i - 1].queue == queue) {
            complete_submission_locked(st, dev, i - 1);
        }
    }
}

static void complete_all_submits_locked(DeviceState *st, VkDevice dev) {
    while (st->pending_submit_count > 0) {
        complete_submission_locked(st, dev, st->pending_submit_count - 1);
    }
}

static void clear_cmd_record_locked(DeviceState *st, VkCommandBuffer cmd) {
    for (int i = 0; i < st->cmd_buf_count; i++) {
        if (st->cmd_bufs[i].cmd == cmd) {
            range_vec_free(&st->cmd_bufs[i].ranges);
            st->cmd_bufs[i] = st->cmd_bufs[--st->cmd_buf_count];
            return;
        }
    }
}

static void append_cmd_range_locked(
    DeviceState *st, VkCommandBuffer cmd, VkDeviceMemory mem, VkDeviceSize off, VkDeviceSize sz) {
    CmdBufRecord *rec = NULL;
    for (int i = 0; i < st->cmd_buf_count; i++) {
        if (st->cmd_bufs[i].cmd == cmd) {
            rec = &st->cmd_bufs[i];
            break;
        }
    }
    if (!rec) {
        if (st->cmd_buf_count >= MAX_CMD_BUFS) return;
        rec = &st->cmd_bufs[st->cmd_buf_count++];
        memset(rec, 0, sizeof(*rec));
        rec->cmd = cmd;
    }
    range_vec_push(&rec->ranges, mem, off, sz);
}

static VkResult layer_CreateImage(
    VkDevice dev, const VkImageCreateInfo *ci, const void *al, VkImage *pImg) {
    PFN_vkCreateImage fn = NULL;
    uint32_t mask = 0;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_create_img;
        mask = st->noncoherent_mask;
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, ci, al, pImg);
    if (res == VK_SUCCESS && mask && ci && pImg) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->image_count < MAX_IMAGES) {
            st->images[st->image_count].image = *pImg;
            st->images[st->image_count].format = ci->format;
            st->image_count++;
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void layer_DestroyImage(VkDevice dev, VkImage img, const void *al) {
    PFN_vkDestroyImage fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_destroy_img;
        for (int i = 0; i < st->image_count; i++) {
            if (st->images[i].image == img) {
                st->images[i] = st->images[--st->image_count];
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(dev, img, al);
}

static void record_buffer_binding_locked(
    DeviceState *st, VkBuffer buf, VkDeviceMemory mem, VkDeviceSize mem_offset) {
    if (!st || !st->noncoherent_mask) return;
    int is_tracked = 0;
    for (int i = 0; i < st->tracked_count; i++) {
        if (st->tracked[i].mem == mem) {
            is_tracked = 1;
            break;
        }
    }
    if (!is_tracked) {
        for (int i = 0; i < st->buffer_count; i++) {
            if (st->buffers[i].buffer == buf) {
                st->buffers[i] = st->buffers[--st->buffer_count];
                break;
            }
        }
        return;
    }
    for (int i = 0; i < st->buffer_count; i++) {
        if (st->buffers[i].buffer == buf) {
            st->buffers[i].mem = mem;
            st->buffers[i].mem_offset = mem_offset;
            return;
        }
    }
    if (st->buffer_count < MAX_BUFFERS) {
        st->buffers[st->buffer_count].buffer = buf;
        st->buffers[st->buffer_count].mem = mem;
        st->buffers[st->buffer_count].mem_offset = mem_offset;
        st->buffers[st->buffer_count].size = VK_WHOLE_SIZE;
        st->buffer_count++;
    }
}

static VkResult layer_CreateBuffer(
    VkDevice dev, const VkBufferCreateInfo *ci, const void *al, VkBuffer *pBuf) {
    PFN_vkCreateBuffer fn = NULL;
    uint32_t mask = 0;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_create_buf;
        mask = st->noncoherent_mask;
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, ci, al, pBuf);
    if (res == VK_SUCCESS && mask && ci && pBuf) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->buffer_count < MAX_BUFFERS) {
            BufferBinding *b = &st->buffers[st->buffer_count++];
            b->buffer = *pBuf;
            b->mem = NULL;
            b->mem_offset = 0;
            b->size = ci->size;
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_BindBufferMemory(
    VkDevice dev, VkBuffer buf, VkDeviceMemory mem, VkDeviceSize offset) {
    PFN_vkBindBufferMemory fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_bind_buf_mem;
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, buf, mem, offset);
    if (res == VK_SUCCESS) {
        pthread_mutex_lock(&g_mu);
        record_buffer_binding_locked(find_device_locked(dev), buf, mem, offset);
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_BindBufferMemory2(
    VkDevice dev, uint32_t bindInfoCount, const VkBindBufferMemoryInfo *pBindInfos) {
    PFN_vkBindBufferMemory2 fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_bind_buf_mem2;
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, bindInfoCount, pBindInfos);
    if (res == VK_SUCCESS && pBindInfos) {
        pthread_mutex_lock(&g_mu);
        DeviceState *st2 = find_device_locked(dev);
        for (uint32_t i = 0; i < bindInfoCount; i++) {
            record_buffer_binding_locked(
                st2, pBindInfos[i].buffer, pBindInfos[i].memory, pBindInfos[i].memoryOffset);
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_BindBufferMemory2KHR(
    VkDevice dev, uint32_t bindInfoCount, const VkBindBufferMemoryInfo *pBindInfos) {
    PFN_vkBindBufferMemory2 fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_bind_buf_mem2_khr;
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, bindInfoCount, pBindInfos);
    if (res == VK_SUCCESS && pBindInfos) {
        pthread_mutex_lock(&g_mu);
        DeviceState *st2 = find_device_locked(dev);
        for (uint32_t i = 0; i < bindInfoCount; i++) {
            record_buffer_binding_locked(
                st2, pBindInfos[i].buffer, pBindInfos[i].memory, pBindInfos[i].memoryOffset);
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void layer_DestroyBuffer(VkDevice dev, VkBuffer buf, const void *al) {
    PFN_vkDestroyBuffer fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_destroy_buf;
        for (int i = 0; i < st->buffer_count; i++) {
            if (st->buffers[i].buffer == buf) {
                st->buffers[i] = st->buffers[--st->buffer_count];
                break;
            }
        }
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(dev, buf, al);
}

static VkResult layer_BeginCommandBuffer(VkCommandBuffer cmd, const void *pBeginInfo) {
    PFN_vkBeginCommandBuffer fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(cmd);
    if (st) {
        fn = st->next_begin_cmd;
        clear_cmd_record_locked(st, cmd);
    }
    pthread_mutex_unlock(&g_mu);
    return fn(cmd, pBeginInfo);
}

static VkResult layer_ResetCommandBuffer(VkCommandBuffer cmd, VkFlags flags) {
    PFN_vkResetCommandBuffer fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(cmd);
    if (st) {
        fn = st->next_reset_cmd;
        clear_cmd_record_locked(st, cmd);
    }
    pthread_mutex_unlock(&g_mu);
    return fn(cmd, flags);
}

static void layer_FreeCommandBuffers(
    VkDevice dev, VkCommandPool pool, uint32_t count, const VkCommandBuffer *pCommandBuffers) {
    PFN_vkFreeCommandBuffers fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_free_cmds;
        if (pCommandBuffers) {
            for (uint32_t i = 0; i < count; i++) {
                clear_cmd_record_locked(st, pCommandBuffers[i]);
            }
        }
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(dev, pool, count, pCommandBuffers);
}

static void layer_CmdCopyImageToBuffer(
    VkCommandBuffer cmd, VkImage srcImage, int32_t srcImageLayout,
    VkBuffer dstBuffer, uint32_t regionCount, const VkBufferImageCopy *pRegions) {
    PFN_vkCmdCopyImageToBuffer fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(cmd);
    if (st) {
        fn = st->next_cmd_copy_img_to_buf;
        if (st->noncoherent_mask && pRegions && regionCount > 0) {
            int32_t img_fmt = -1;
            for (int i = 0; i < st->image_count; i++) {
                if (st->images[i].image == srcImage) {
                    img_fmt = st->images[i].format;
                    break;
                }
            }
            for (int i = 0; i < st->buffer_count; i++) {
                if (st->buffers[i].buffer == dstBuffer && st->buffers[i].mem != NULL) {
                    VkDeviceMemory mem = st->buffers[i].mem;
                    VkDeviceSize base = st->buffers[i].mem_offset;
                    VkDeviceSize buf_sz = st->buffers[i].size;
                    for (uint32_t r = 0; r < regionCount; r++) {
                        const VkBufferImageCopy *reg = &pRegions[r];
                        VkDeviceSize off = reg->bufferOffset;
                        if (buf_sz != VK_WHOLE_SIZE && off >= buf_sz) continue;
                        VkDeviceSize rem = (buf_sz == VK_WHOLE_SIZE) ? VK_WHOLE_SIZE : (buf_sz - off);
                        VkDeviceSize byte_len = rem;
                        uint32_t texel_bytes = (img_fmt >= 0)
                            ? format_texel_bytes(img_fmt, reg->aspectMask)
                            : 0;
                        if (texel_bytes > 0) {
                            uint64_t w = reg->imageExtent[0];
                            uint64_t h = reg->imageExtent[1];
                            uint64_t d = reg->imageExtent[2] ? reg->imageExtent[2] : 1;
                            uint64_t layers = reg->layerCount ? reg->layerCount : 1;
                            if (w == 0 || h == 0) continue;
                            uint64_t row_texels = reg->bufferRowLength ? reg->bufferRowLength : w;
                            uint64_t img_rows = reg->bufferImageHeight ? reg->bufferImageHeight : h;
                            uint64_t slices = d * layers;
                            uint64_t texel_span = (slices - 1) * img_rows * row_texels +
                                                  (h - 1) * row_texels + w;
                            if (texel_span <= UINT64_MAX / texel_bytes) {
                                uint64_t exact = texel_span * texel_bytes;
                                if (rem == VK_WHOLE_SIZE || exact < rem) {
                                    byte_len = exact;
                                }
                            }
                        }
                        append_cmd_range_locked(st, cmd, mem, base + off, byte_len);
                    }
                    break;
                }
            }
        }
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(cmd, srcImage, srcImageLayout, dstBuffer, regionCount, pRegions);
}

static void layer_CmdCopyBuffer(
    VkCommandBuffer cmd, VkBuffer srcBuffer, VkBuffer dstBuffer,
    uint32_t regionCount, const VkBufferCopy *pRegions) {
    PFN_vkCmdCopyBuffer fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(cmd);
    if (st) {
        fn = st->next_cmd_copy_buf;
        if (st->noncoherent_mask && pRegions) {
            for (int i = 0; i < st->buffer_count; i++) {
                if (st->buffers[i].buffer == dstBuffer && st->buffers[i].mem != NULL) {
                    VkDeviceMemory mem = st->buffers[i].mem;
                    VkDeviceSize base = st->buffers[i].mem_offset;
                    for (uint32_t r = 0; r < regionCount; r++) {
                        append_cmd_range_locked(
                            st, cmd, mem, base + pRegions[r].dstOffset, pRegions[r].size);
                    }
                    break;
                }
            }
        }
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(cmd, srcBuffer, dstBuffer, regionCount, pRegions);
}

static VkResult layer_QueueSubmit(
    VkQueue queue, uint32_t submitCount, const VkSubmitInfo *pSubmits, VkFence fence) {
    PFN_vkQueueSubmit fn = NULL;
    uint64_t registered_id = 0;

    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(queue);
    if (!st) st = find_device_by_queue_locked(queue);
    if (st) {
        fn = st->next_queue_submit;
        if (st->noncoherent_mask && ((pSubmits && submitCount > 0) || fence != NULL)) {
            PendingSubmit sub;
            memset(&sub, 0, sizeof(sub));
            sub.queue = queue;
            sub.fence = fence;
            if (pSubmits) {
                for (uint32_t s = 0; s < submitCount; s++) {
                    const VkSubmitInfo *si = &pSubmits[s];
                    if (!si->pCommandBuffers) continue;
                    for (uint32_t c = 0; c < si->commandBufferCount; c++) {
                        VkCommandBuffer cb = si->pCommandBuffers[c];
                        for (int k = 0; k < st->cmd_buf_count; k++) {
                            if (st->cmd_bufs[k].cmd == cb) {
                                for (size_t r = 0; r < st->cmd_bufs[k].ranges.count; r++) {
                                    MemRange mr = st->cmd_bufs[k].ranges.items[r];
                                    range_vec_push(&sub.ranges, mr.mem, mr.offset, mr.size);
                                }
                                break;
                            }
                        }
                    }
                }
            }
            if (sub.ranges.count > 0 || fence != NULL) {
                if (st->pending_submit_count == st->pending_submit_cap) {
                    size_t new_cap = st->pending_submit_cap ? st->pending_submit_cap * 2 : 64;
                    PendingSubmit *grown = realloc(
                        st->pending_submits, new_cap * sizeof(PendingSubmit));
                    if (!grown) {
                        range_vec_free(&sub.ranges);
                        pthread_mutex_unlock(&g_mu);
                        return VK_ERROR_OUT_OF_HOST_MEMORY;
                    }
                    st->pending_submits = grown;
                    st->pending_submit_cap = new_cap;
                }
                registered_id = ++st->next_submit_id;
                sub.submit_id = registered_id;
                st->pending_submits[st->pending_submit_count++] = sub;
            }
        }
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(queue, submitCount, pSubmits, fence);
    if (res != VK_SUCCESS && registered_id != 0) {
        pthread_mutex_lock(&g_mu);
        st = find_device_by_key_locked(queue);
        if (!st) st = find_device_by_queue_locked(queue);
        if (st) {
            for (size_t i = st->pending_submit_count; i > 0; i--) {
                if (st->pending_submits[i - 1].submit_id == registered_id) {
                    range_vec_free(&st->pending_submits[i - 1].ranges);
                    st->pending_submits[i - 1] =
                        st->pending_submits[--st->pending_submit_count];
                    break;
                }
            }
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void register_queue(VkDevice dev, VkQueue q) {
    if (!q) return;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        int found = 0;
        for (int i = 0; i < st->queue_count; i++) {
            if (st->queues[i] == q) {
                found = 1;
                break;
            }
        }
        if (!found && st->queue_count < MAX_QUEUES) {
            st->queues[st->queue_count++] = q;
        }
    }
    pthread_mutex_unlock(&g_mu);
}

static void layer_GetDeviceQueue(VkDevice dev, uint32_t family, uint32_t idx, VkQueue *pQueue) {
    PFN_vkGetDeviceQueue fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_get_device_queue;
    pthread_mutex_unlock(&g_mu);

    fn(dev, family, idx, pQueue);
    if (pQueue) register_queue(dev, *pQueue);
}

static void layer_GetDeviceQueue2(VkDevice dev, const void *info, VkQueue *pQueue) {
    PFN_vkGetDeviceQueue2 fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_get_device_queue2;
    pthread_mutex_unlock(&g_mu);

    fn(dev, info, pQueue);
    if (pQueue) register_queue(dev, *pQueue);
}

static VkResult layer_AllocateMemory(
    VkDevice dev, const VkMemoryAllocateInfo *ai, const void *al, VkDeviceMemory *mem) {
    PFN_vkAllocateMemory fn = NULL;
    uint32_t mask = 0;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_alloc_mem;
        mask = st->noncoherent_mask;
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, ai, al, mem);
    if (res == VK_SUCCESS && mask && (mask & (1u << ai->memoryTypeIndex))) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->tracked_count < MAX_TRACKED) {
            TrackedMem *tm = &st->tracked[st->tracked_count++];
            memset(tm, 0, sizeof(*tm));
            tm->mem = *mem;
            tm->alloc_size = ai->allocationSize;
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void layer_FreeMemory(VkDevice dev, VkDeviceMemory mem, const void *al) {
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    PFN_vkFreeMemory fn = st ? st->next_free_mem : NULL;
    if (st) {
        for (int i = 0; i < st->tracked_count; i++) {
            if (st->tracked[i].mem == mem) {
                range_vec_free(&st->tracked[i].completed_ranges);
                st->tracked[i] = st->tracked[--st->tracked_count];
                break;
            }
        }
        for (int i = st->buffer_count - 1; i >= 0; i--) {
            if (st->buffers[i].mem == mem) {
                st->buffers[i] = st->buffers[--st->buffer_count];
            }
        }
        for (int i = 0; i < st->cmd_buf_count; i++) {
            range_vec_remove_mem(&st->cmd_bufs[i].ranges, mem);
        }
        for (size_t i = 0; i < st->pending_submit_count; i++) {
            range_vec_remove_mem(&st->pending_submits[i].ranges, mem);
        }
    }
    if (fn) fn(dev, mem, al);
    pthread_mutex_unlock(&g_mu);
}

static VkResult layer_MapMemory(
    VkDevice dev, VkDeviceMemory mem, VkDeviceSize off, VkDeviceSize sz, VkFlags fl, void **pp) {
    PFN_vkMapMemory fn = NULL;
    int is_tracked = 0;
    VkDeviceSize map_off = off;
    VkDeviceSize map_sz = sz;

    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_map_mem;
        if (st->noncoherent_mask) {
            for (int i = 0; i < st->tracked_count; i++) {
                if (st->tracked[i].mem == mem) {
                    is_tracked = 1;
                    compute_aligned_map_range(
                        st->tracked[i].alloc_size, off, sz,
                        st->non_coherent_atom_size, &map_off, &map_sz);
                    break;
                }
            }
        }
    }
    pthread_mutex_unlock(&g_mu);

    void *raw_ptr = NULL;
    VkResult res = fn(dev, mem, map_off, map_sz, fl, is_tracked ? &raw_ptr : pp);
    if (res == VK_SUCCESS && is_tracked) {
        if (pp) {
            *pp = (void *)((unsigned char *)raw_ptr + (off - map_off));
        }
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->noncoherent_mask) {
            for (int i = 0; i < st->tracked_count; i++) {
                TrackedMem *tm = &st->tracked[i];
                if (tm->mem == mem) {
                    tm->mapped_start = map_off;
                    tm->mapped_size = map_sz;
                    tm->mapped = 1;
                    RangeVec prev = tm->completed_ranges;
                    memset(&tm->completed_ranges, 0, sizeof(tm->completed_ranges));
                    for (size_t r = 0; r < prev.count; r++) {
                        invalidate_subrange_and_retain_locked(
                            st, dev, tm, prev.items[r].offset, prev.items[r].size,
                            &tm->completed_ranges);
                    }
                    range_vec_free(&prev);
                    break;
                }
            }
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void layer_UnmapMemory(VkDevice dev, VkDeviceMemory mem) {
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    PFN_vkUnmapMemory fn = st ? st->next_unmap_mem : NULL;
    if (st) {
        for (int i = 0; i < st->tracked_count; i++) {
            if (st->tracked[i].mem == mem) {
                st->tracked[i].mapped = 0;
                st->tracked[i].mapped_start = 0;
                st->tracked[i].mapped_size = 0;
                break;
            }
        }
    }
    if (fn) fn(dev, mem);
    pthread_mutex_unlock(&g_mu);
}

static VkResult layer_WaitForFences(
    VkDevice dev, uint32_t count, const VkFence *fences, VkBool32 waitAll, uint64_t timeout) {
    PFN_vkWaitForFences fn = NULL;
    PFN_vkGetFenceStatus get_status = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_wait_fences;
        get_status = st->next_get_fence_status;
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, count, fences, waitAll, timeout);
    if (res == VK_SUCCESS && fences && count > 0) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->noncoherent_mask) {
            for (uint32_t i = 0; i < count; i++) {
                if (waitAll || count == 1 || (get_status && get_status(dev, fences[i]) == VK_SUCCESS)) {
                    complete_submits_for_fence_locked(st, dev, fences[i]);
                }
            }
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_GetFenceStatus(VkDevice dev, VkFence fence) {
    PFN_vkGetFenceStatus fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_get_fence_status;
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev, fence);
    if (res == VK_SUCCESS) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->noncoherent_mask) {
            complete_submits_for_fence_locked(st, dev, fence);
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_QueueWaitIdle(VkQueue q) {
    PFN_vkQueueWaitIdle fn = NULL;
    VkDevice dev = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_by_key_locked(q);
    if (!st) st = find_device_by_queue_locked(q);
    if (st) {
        fn = st->next_queue_wait_idle;
        dev = st->device;
    }
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(q);
    if (res == VK_SUCCESS && dev) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->noncoherent_mask) {
            complete_submits_for_queue_locked(st, dev, q);
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static VkResult layer_DeviceWaitIdle(VkDevice dev) {
    PFN_vkDeviceWaitIdle fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) fn = st->next_device_wait_idle;
    pthread_mutex_unlock(&g_mu);

    VkResult res = fn(dev);
    if (res == VK_SUCCESS) {
        pthread_mutex_lock(&g_mu);
        st = find_device_locked(dev);
        if (st && st->noncoherent_mask) {
            complete_all_submits_locked(st, dev);
        }
        pthread_mutex_unlock(&g_mu);
    }
    return res;
}

static void layer_DestroyDevice(VkDevice dev, const void *al) {
    PFN_vkDestroyDevice fn = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) {
        fn = st->next_destroy_device;
        for (int i = 0; i < st->tracked_count; i++) {
            range_vec_free(&st->tracked[i].completed_ranges);
        }
        for (int i = 0; i < st->cmd_buf_count; i++) {
            range_vec_free(&st->cmd_bufs[i].ranges);
        }
        for (size_t i = 0; i < st->pending_submit_count; i++) {
            range_vec_free(&st->pending_submits[i].ranges);
        }
        free(st->pending_submits);
        memset(st, 0, sizeof(*st));
    }
    pthread_mutex_unlock(&g_mu);

    if (fn) fn(dev, al);
}

static PFN_vkVoidFunction lookup_device_wrapper(const char *name) {
    if (!strcmp(name, "vkDestroyDevice")) return (PFN_vkVoidFunction)layer_DestroyDevice;
    if (!strcmp(name, "vkGetDeviceQueue")) return (PFN_vkVoidFunction)layer_GetDeviceQueue;
    if (!strcmp(name, "vkGetDeviceQueue2")) return (PFN_vkVoidFunction)layer_GetDeviceQueue2;
    if (!strcmp(name, "vkAllocateMemory")) return (PFN_vkVoidFunction)layer_AllocateMemory;
    if (!strcmp(name, "vkFreeMemory")) return (PFN_vkVoidFunction)layer_FreeMemory;
    if (!strcmp(name, "vkMapMemory")) return (PFN_vkVoidFunction)layer_MapMemory;
    if (!strcmp(name, "vkUnmapMemory")) return (PFN_vkVoidFunction)layer_UnmapMemory;
    if (!strcmp(name, "vkCreateBuffer")) return (PFN_vkVoidFunction)layer_CreateBuffer;
    if (!strcmp(name, "vkBindBufferMemory")) return (PFN_vkVoidFunction)layer_BindBufferMemory;
    if (!strcmp(name, "vkBindBufferMemory2")) return (PFN_vkVoidFunction)layer_BindBufferMemory2;
    if (!strcmp(name, "vkBindBufferMemory2KHR")) return (PFN_vkVoidFunction)layer_BindBufferMemory2KHR;
    if (!strcmp(name, "vkDestroyBuffer")) return (PFN_vkVoidFunction)layer_DestroyBuffer;
    if (!strcmp(name, "vkCreateImage")) return (PFN_vkVoidFunction)layer_CreateImage;
    if (!strcmp(name, "vkDestroyImage")) return (PFN_vkVoidFunction)layer_DestroyImage;
    if (!strcmp(name, "vkBeginCommandBuffer")) return (PFN_vkVoidFunction)layer_BeginCommandBuffer;
    if (!strcmp(name, "vkResetCommandBuffer")) return (PFN_vkVoidFunction)layer_ResetCommandBuffer;
    if (!strcmp(name, "vkFreeCommandBuffers")) return (PFN_vkVoidFunction)layer_FreeCommandBuffers;
    if (!strcmp(name, "vkCmdCopyImageToBuffer")) return (PFN_vkVoidFunction)layer_CmdCopyImageToBuffer;
    if (!strcmp(name, "vkCmdCopyBuffer")) return (PFN_vkVoidFunction)layer_CmdCopyBuffer;
    if (!strcmp(name, "vkQueueSubmit")) return (PFN_vkVoidFunction)layer_QueueSubmit;
    if (!strcmp(name, "vkWaitForFences")) return (PFN_vkVoidFunction)layer_WaitForFences;
    if (!strcmp(name, "vkGetFenceStatus")) return (PFN_vkVoidFunction)layer_GetFenceStatus;
    if (!strcmp(name, "vkQueueWaitIdle")) return (PFN_vkVoidFunction)layer_QueueWaitIdle;
    if (!strcmp(name, "vkDeviceWaitIdle")) return (PFN_vkVoidFunction)layer_DeviceWaitIdle;
    return NULL;
}

static PFN_vkVoidFunction layer_GetDeviceProcAddr(VkDevice dev, const char *name) {
    if (!strcmp(name, "vkGetDeviceProcAddr")) return (PFN_vkVoidFunction)layer_GetDeviceProcAddr;

    PFN_vkGetDeviceProcAddr gdpa = NULL;
    pthread_mutex_lock(&g_mu);
    DeviceState *st = find_device_locked(dev);
    if (st) gdpa = st->next_gdpa;
    pthread_mutex_unlock(&g_mu);
    if (!gdpa) return NULL;

    PFN_vkVoidFunction downstream = gdpa(dev, name);
    if (!downstream) return NULL;

    PFN_vkVoidFunction wrapper = lookup_device_wrapper(name);
    return wrapper ? wrapper : downstream;
}

__attribute__((visibility("default")))
PFN_vkVoidFunction vkGetDeviceProcAddr(VkDevice dev, const char *name) {
    return layer_GetDeviceProcAddr(dev, name);
}

static VkResult layer_CreateDevice(
    VkPhysicalDevice phys, const VkDeviceCreateInfo *ci, const void *al, VkDevice *dev) {
    VkLayerDeviceCreateInfo *link = (VkLayerDeviceCreateInfo *)ci->pNext;
    while (link && !(link->sType == VK_STRUCTURE_TYPE_LOADER_DEVICE_CREATE_INFO && link->function == 0)) {
        link = (VkLayerDeviceCreateInfo *)link->pNext;
    }
    if (!link) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    PFN_vkGetInstanceProcAddr gipa = link->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    PFN_vkGetDeviceProcAddr gdpa = link->u.pLayerInfo->pfnNextGetDeviceProcAddr;
    link->u.pLayerInfo = link->u.pLayerInfo->pNext;

    VkInstance parent_inst = NULL;
    PFN_vkGetPhysicalDeviceMemoryProperties get_mem_props = NULL;
    PFN_vkGetPhysicalDeviceProperties get_props = NULL;
    pthread_mutex_lock(&g_mu);
    InstanceState *ist = find_instance_locked(phys);
    if (ist) {
        parent_inst = ist->instance;
        get_mem_props = ist->next_get_mem_props;
        get_props = ist->next_get_props;
    }
    pthread_mutex_unlock(&g_mu);

    uint32_t noncoherent_mask = 0;
    if (get_mem_props) {
        VkPhysicalDeviceMemoryProperties mp;
        get_mem_props(phys, &mp);
        for (uint32_t i = 0; i < mp.memoryTypeCount && i < 32; i++) {
            uint32_t f = mp.memoryTypes[i].propertyFlags;
            if ((f & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) &&
                !(f & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)) {
                noncoherent_mask |= (1u << i);
            }
        }
    }

    VkDeviceSize non_coherent_atom_size = 64;
    if (get_props) {
        unsigned char props_buf[VK_PROPS_BUFFER_SIZE];
        memset(props_buf, 0, sizeof(props_buf));
        get_props(phys, props_buf);
        VkDeviceSize queried = 0;
        memcpy(&queried, props_buf + VK_PROPS_NON_COHERENT_ATOM_SIZE_OFFSET, sizeof(queried));
        if (queried > 0) {
            non_coherent_atom_size = queried;
        }
    }

    PFN_vkCreateDevice next_cd = (PFN_vkCreateDevice)gipa(parent_inst, "vkCreateDevice");
    if (!next_cd) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult res = next_cd(phys, ci, al, dev);
    if (res == VK_SUCCESS) {
        int registered = 0;
        pthread_mutex_lock(&g_mu);
        for (int i = 0; i < MAX_DEVICES; i++) {
            if (g_devices[i].device == NULL) {
                DeviceState *st = &g_devices[i];
                memset(st, 0, sizeof(*st));
                st->dispatch_key = dispatch_key(*dev);
                st->device = *dev;
                st->noncoherent_mask = noncoherent_mask;
                st->non_coherent_atom_size = non_coherent_atom_size;
                st->next_gdpa = gdpa;
                st->next_destroy_device = (PFN_vkDestroyDevice)gdpa(*dev, "vkDestroyDevice");
                st->next_get_device_queue = (PFN_vkGetDeviceQueue)gdpa(*dev, "vkGetDeviceQueue");
                st->next_get_device_queue2 = (PFN_vkGetDeviceQueue2)gdpa(*dev, "vkGetDeviceQueue2");
                st->next_alloc_mem = (PFN_vkAllocateMemory)gdpa(*dev, "vkAllocateMemory");
                st->next_free_mem = (PFN_vkFreeMemory)gdpa(*dev, "vkFreeMemory");
                st->next_map_mem = (PFN_vkMapMemory)gdpa(*dev, "vkMapMemory");
                st->next_unmap_mem = (PFN_vkUnmapMemory)gdpa(*dev, "vkUnmapMemory");
                st->next_invalidate = (PFN_vkInvalidateMappedMemoryRanges)gdpa(*dev, "vkInvalidateMappedMemoryRanges");
                st->next_create_buf = (PFN_vkCreateBuffer)gdpa(*dev, "vkCreateBuffer");
                st->next_bind_buf_mem = (PFN_vkBindBufferMemory)gdpa(*dev, "vkBindBufferMemory");
                st->next_bind_buf_mem2 = (PFN_vkBindBufferMemory2)gdpa(*dev, "vkBindBufferMemory2");
                st->next_bind_buf_mem2_khr = (PFN_vkBindBufferMemory2)gdpa(*dev, "vkBindBufferMemory2KHR");
                st->next_destroy_buf = (PFN_vkDestroyBuffer)gdpa(*dev, "vkDestroyBuffer");
                st->next_create_img = (PFN_vkCreateImage)gdpa(*dev, "vkCreateImage");
                st->next_destroy_img = (PFN_vkDestroyImage)gdpa(*dev, "vkDestroyImage");
                st->next_begin_cmd = (PFN_vkBeginCommandBuffer)gdpa(*dev, "vkBeginCommandBuffer");
                st->next_reset_cmd = (PFN_vkResetCommandBuffer)gdpa(*dev, "vkResetCommandBuffer");
                st->next_free_cmds = (PFN_vkFreeCommandBuffers)gdpa(*dev, "vkFreeCommandBuffers");
                st->next_cmd_copy_img_to_buf = (PFN_vkCmdCopyImageToBuffer)gdpa(*dev, "vkCmdCopyImageToBuffer");
                st->next_cmd_copy_buf = (PFN_vkCmdCopyBuffer)gdpa(*dev, "vkCmdCopyBuffer");
                st->next_queue_submit = (PFN_vkQueueSubmit)gdpa(*dev, "vkQueueSubmit");
                st->next_wait_fences = (PFN_vkWaitForFences)gdpa(*dev, "vkWaitForFences");
                st->next_get_fence_status = (PFN_vkGetFenceStatus)gdpa(*dev, "vkGetFenceStatus");
                st->next_queue_wait_idle = (PFN_vkQueueWaitIdle)gdpa(*dev, "vkQueueWaitIdle");
                st->next_device_wait_idle = (PFN_vkDeviceWaitIdle)gdpa(*dev, "vkDeviceWaitIdle");
                registered = 1;
                break;
            }
        }
        pthread_mutex_unlock(&g_mu);
        if (!registered) {
            PFN_vkDestroyDevice destroy_fn = (PFN_vkDestroyDevice)gdpa(*dev, "vkDestroyDevice");
            if (destroy_fn) destroy_fn(*dev, al);
            *dev = NULL;
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
    }
    return res;
}

static void layer_DestroyInstance(VkInstance inst, const void *al) {
    PFN_vkDestroyInstance fn = NULL;
    pthread_mutex_lock(&g_mu);
    InstanceState *ist = find_instance_locked(inst);
    if (ist) {
        fn = ist->next_destroy_instance;
        memset(ist, 0, sizeof(*ist));
    }
    pthread_mutex_unlock(&g_mu);
    if (fn) fn(inst, al);
}

static VkResult layer_CreateInstance(
    const VkInstanceCreateInfo *ci, const void *al, VkInstance *inst) {
    VkLayerInstanceCreateInfo *link = (VkLayerInstanceCreateInfo *)ci->pNext;
    while (link && !(link->sType == VK_STRUCTURE_TYPE_LOADER_INSTANCE_CREATE_INFO && link->function == 0)) {
        link = (VkLayerInstanceCreateInfo *)link->pNext;
    }
    if (!link) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    PFN_vkGetInstanceProcAddr gipa = link->u.pLayerInfo->pfnNextGetInstanceProcAddr;
    link->u.pLayerInfo = link->u.pLayerInfo->pNext;

    PFN_vkCreateInstance next_ci = (PFN_vkCreateInstance)gipa(NULL, "vkCreateInstance");
    if (!next_ci) {
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult res = next_ci(ci, al, inst);
    if (res == VK_SUCCESS) {
        int registered = 0;
        pthread_mutex_lock(&g_mu);
        for (int i = 0; i < MAX_INSTANCES; i++) {
            if (g_instances[i].instance == NULL) {
                InstanceState *ist = &g_instances[i];
                memset(ist, 0, sizeof(*ist));
                ist->dispatch_key = dispatch_key(*inst);
                ist->instance = *inst;
                ist->next_gipa = gipa;
                ist->next_destroy_instance = (PFN_vkDestroyInstance)gipa(*inst, "vkDestroyInstance");
                ist->next_enum_dev_ext = (PFN_vkEnumerateDeviceExtensionProperties)
                    gipa(*inst, "vkEnumerateDeviceExtensionProperties");
                ist->next_get_props = (PFN_vkGetPhysicalDeviceProperties)
                    gipa(*inst, "vkGetPhysicalDeviceProperties");
                ist->next_get_features2 = (PFN_vkGetPhysicalDeviceFeatures2)
                    gipa(*inst, "vkGetPhysicalDeviceFeatures2");
                if (!ist->next_get_features2) {
                    ist->next_get_features2 = (PFN_vkGetPhysicalDeviceFeatures2)
                        gipa(*inst, "vkGetPhysicalDeviceFeatures2KHR");
                }
                ist->next_get_mem_props = (PFN_vkGetPhysicalDeviceMemoryProperties)
                    gipa(*inst, "vkGetPhysicalDeviceMemoryProperties");
                registered = 1;
                break;
            }
        }
        pthread_mutex_unlock(&g_mu);
        if (!registered) {
            PFN_vkDestroyInstance destroy_fn = (PFN_vkDestroyInstance)gipa(*inst, "vkDestroyInstance");
            if (destroy_fn) destroy_fn(*inst, al);
            *inst = NULL;
            return VK_ERROR_OUT_OF_HOST_MEMORY;
        }
    }
    return res;
}

static PFN_vkVoidFunction layer_GetInstanceProcAddr(VkInstance inst, const char *name) {
    if (!strcmp(name, "vkGetInstanceProcAddr")) return (PFN_vkVoidFunction)layer_GetInstanceProcAddr;
    if (!strcmp(name, "vkCreateInstance")) return (PFN_vkVoidFunction)layer_CreateInstance;
    if (!strcmp(name, "vkDestroyInstance")) return (PFN_vkVoidFunction)layer_DestroyInstance;
    if (!strcmp(name, "vkCreateDevice")) return (PFN_vkVoidFunction)layer_CreateDevice;
    if (!strcmp(name, "vkEnumerateDeviceExtensionProperties")) return (PFN_vkVoidFunction)layer_EnumerateDeviceExtensionProperties;

    PFN_vkGetInstanceProcAddr gipa = NULL;
    pthread_mutex_lock(&g_mu);
    InstanceState *ist = find_instance_locked(inst);
    if (ist) gipa = ist->next_gipa;
    pthread_mutex_unlock(&g_mu);
    if (!gipa) return NULL;

    PFN_vkVoidFunction downstream = gipa(inst, name);
    if (!downstream) return NULL;

    if (!strcmp(name, "vkGetDeviceProcAddr")) return (PFN_vkVoidFunction)layer_GetDeviceProcAddr;
    PFN_vkVoidFunction wrapper = lookup_device_wrapper(name);
    return wrapper ? wrapper : downstream;
}

__attribute__((visibility("default")))
PFN_vkVoidFunction vkGetInstanceProcAddr(VkInstance inst, const char *name) {
    return layer_GetInstanceProcAddr(inst, name);
}

__attribute__((visibility("default")))
VkResult vkNegotiateLoaderLayerInterfaceVersion(VkNegotiateLayerInterface *pVersionStruct) {
    if (pVersionStruct->loaderLayerInterfaceVersion > 2) {
        pVersionStruct->loaderLayerInterfaceVersion = 2;
    }
    pVersionStruct->pfnGetInstanceProcAddr = layer_GetInstanceProcAddr;
    pVersionStruct->pfnGetDeviceProcAddr = layer_GetDeviceProcAddr;
    pVersionStruct->pfnGetPhysicalDeviceProcAddr = NULL;
    return VK_SUCCESS;
}

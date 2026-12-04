// SPDX-License-Identifier: GPL-2.0
/* Headless Vulkan 1.0 compute backend. Buffers and command recording are reused
 * across frames. Only host-visible input/output buffers are mapped; no window,
 * shader compiler, or language runtime is needed after the library is built.
 */
#include <vulkan/vulkan.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "build/shaders.h"

#define PIXELS (1280u * 800u)
#define OUTPUT_BYTES (1280u * 720u * 2u)
#define PARAM_WORDS (8u + 4096u + 3072u)
#define BUFFER_COUNT 5

struct buffer {
 VkBuffer buffer;
 VkDeviceMemory memory;
 VkDeviceSize size;
 void *mapped;
 bool coherent;
};
struct context {
 VkInstance instance;
 VkPhysicalDevice physical;
 VkDevice device;
 VkQueue queue;
 VkPhysicalDeviceMemoryProperties memory;
 struct buffer buffers[BUFFER_COUNT];
 VkDescriptorSetLayout descriptors;
 VkDescriptorPool descriptor_pool;
 VkDescriptorSet descriptor_set;
 VkPipelineLayout layout;
 VkPipeline pipelines[3];
 VkCommandPool command_pool;
 VkCommandBuffer commands;
 VkFence fence;
 bool in_flight;
};

static int checked(VkResult result,const char *operation)
{
 if(result==VK_SUCCESS)return 0;
 fprintf(stderr,"ipu4-gpu: %s failed (%d)\n",operation,(int)result);
 return -1;
}
#define VK_TRY(call) do { if(checked((call),#call)<0)goto fail; } while(0)

void ipu4_gpu_destroy(void *handle)
{
 struct context *c=handle;
 if(!c)return;
 if(c->device) {
  /* A completed frame's fence already covers all recorded work. Partial
   * submission failures still require device quiescence before freeing it.
   */
  if(c->in_flight)vkDeviceWaitIdle(c->device);
  if(c->fence)vkDestroyFence(c->device,c->fence,NULL);
  if(c->command_pool)vkDestroyCommandPool(c->device,c->command_pool,NULL);
  for(unsigned int i=0;i<3;i++)if(c->pipelines[i])vkDestroyPipeline(c->device,c->pipelines[i],NULL);
  if(c->layout)vkDestroyPipelineLayout(c->device,c->layout,NULL);
  if(c->descriptor_pool)vkDestroyDescriptorPool(c->device,c->descriptor_pool,NULL);
  if(c->descriptors)vkDestroyDescriptorSetLayout(c->device,c->descriptors,NULL);
  for(unsigned int i=0;i<BUFFER_COUNT;i++) {
   struct buffer *b=&c->buffers[i];
   if(b->mapped)vkUnmapMemory(c->device,b->memory);
   if(b->buffer)vkDestroyBuffer(c->device,b->buffer,NULL);
   if(b->memory)vkFreeMemory(c->device,b->memory,NULL);
  }
  vkDestroyDevice(c->device,NULL);
 }
 if(c->instance)vkDestroyInstance(c->instance,NULL);
 free(c);
}

static int make_buffer(struct context *c,unsigned int index,VkDeviceSize size,bool host,bool readback)
{
 struct buffer *b=&c->buffers[index];
 VkBufferCreateInfo create={.sType=VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO,.size=size,
  .usage=VK_BUFFER_USAGE_STORAGE_BUFFER_BIT,.sharingMode=VK_SHARING_MODE_EXCLUSIVE};
 VK_TRY(vkCreateBuffer(c->device,&create,NULL,&b->buffer));
 VkMemoryRequirements requirements;
 vkGetBufferMemoryRequirements(c->device,b->buffer,&requirements);
 int best=-1,score=-1;
 for(uint32_t i=0;i<c->memory.memoryTypeCount;i++) {
  VkMemoryPropertyFlags flags=c->memory.memoryTypes[i].propertyFlags;
  if(!(requirements.memoryTypeBits&(1u<<i)))continue;
  if(host && !(flags&VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT))continue;
  int candidate=((flags&VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)?2:0)+
   ((flags&VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)?4:0)+
   ((readback && (flags&VK_MEMORY_PROPERTY_HOST_CACHED_BIT))?8:0);
  if(candidate>score){best=(int)i;score=candidate;}
 }
 if(best<0){fprintf(stderr,"ipu4-gpu: no compatible memory type\n");return -1;}
 VkMemoryAllocateInfo allocation={.sType=VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO,
  .allocationSize=requirements.size,.memoryTypeIndex=(uint32_t)best};
 VK_TRY(vkAllocateMemory(c->device,&allocation,NULL,&b->memory));
 VK_TRY(vkBindBufferMemory(c->device,b->buffer,b->memory,0));
 b->size=size;
 b->coherent=(c->memory.memoryTypes[best].propertyFlags&VK_MEMORY_PROPERTY_HOST_COHERENT_BIT)!=0;
 if(host)VK_TRY(vkMapMemory(c->device,b->memory,0,VK_WHOLE_SIZE,0,&b->mapped));
 return 0;
fail:
 return -1;
}

static int flush_buffer(struct context *c,unsigned int index,bool invalidate)
{
 struct buffer *b=&c->buffers[index];
 if(b->coherent)return 0;
 VkMappedMemoryRange range={.sType=VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE,
  .memory=b->memory,.offset=0,.size=VK_WHOLE_SIZE};
 return checked(invalidate?vkInvalidateMappedMemoryRanges(c->device,1,&range):
  vkFlushMappedMemoryRanges(c->device,1,&range),invalidate?"invalidate output":"flush input");
}
static int dispatch(struct context *c)
{
 if(flush_buffer(c,0,false)<0 || flush_buffer(c,4,false)<0)return -1;
 if(checked(vkResetFences(c->device,1,&c->fence),"reset fence")<0)return -1;
 VkSubmitInfo submit={.sType=VK_STRUCTURE_TYPE_SUBMIT_INFO,.commandBufferCount=1,
  .pCommandBuffers=&c->commands};
 if(checked(vkQueueSubmit(c->queue,1,&submit,c->fence),"submit ISP")<0)return -1;
 c->in_flight=true;
 if(checked(vkWaitForFences(c->device,1,&c->fence,VK_TRUE,2000000000ULL),"wait for ISP")<0)return -1;
 c->in_flight=false;
 return flush_buffer(c,3,true);
}

uint32_t ipu4_gpu_abi_version(void){return 1;}
void *ipu4_gpu_create(void)
{
 const uint16_t endian=1;
 if(*(const uint8_t *)&endian!=1)return NULL;
 struct context *c=calloc(1,sizeof(*c));
 if(!c)return NULL;
 VkApplicationInfo application={.sType=VK_STRUCTURE_TYPE_APPLICATION_INFO,
  .pApplicationName="IPU4 camera ISP",.applicationVersion=1,.apiVersion=VK_API_VERSION_1_0};
 VkInstanceCreateInfo instance={.sType=VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,.pApplicationInfo=&application};
 VK_TRY(vkCreateInstance(&instance,NULL,&c->instance));
 uint32_t count=0;
 VK_TRY(vkEnumeratePhysicalDevices(c->instance,&count,NULL));
 if(!count)goto fail;
 VkPhysicalDevice *devices=calloc(count,sizeof(*devices));
 if(!devices)goto fail;
 VkResult result=vkEnumeratePhysicalDevices(c->instance,&count,devices);
 if(result!=VK_SUCCESS){free(devices);goto fail;}
 uint32_t family=UINT32_MAX;
 VkPhysicalDeviceProperties properties={0};
 for(uint32_t i=0;i<count && !c->physical;i++) {
  vkGetPhysicalDeviceProperties(devices[i],&properties);
  if(properties.deviceType!=VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU &&
     properties.deviceType!=VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU)continue;
  uint32_t families=0;
  vkGetPhysicalDeviceQueueFamilyProperties(devices[i],&families,NULL);
  VkQueueFamilyProperties *queues=calloc(families,sizeof(*queues));
  if(!queues)continue;
  vkGetPhysicalDeviceQueueFamilyProperties(devices[i],&families,queues);
  for(uint32_t j=0;j<families;j++)if(queues[j].queueCount && (queues[j].queueFlags&VK_QUEUE_COMPUTE_BIT)) {
   family=j;c->physical=devices[i];break;
  }
  free(queues);
 }
 free(devices);
 if(!c->physical){fprintf(stderr,"ipu4-gpu: no hardware Vulkan compute device\n");goto fail;}
 if(properties.limits.maxStorageBufferRange<PIXELS*4u ||
    properties.limits.maxPerStageDescriptorStorageBuffers<BUFFER_COUNT)goto fail;
 float priority=1;
 VkDeviceQueueCreateInfo queue={.sType=VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO,
  .queueFamilyIndex=family,.queueCount=1,.pQueuePriorities=&priority};
 VkDeviceCreateInfo device={.sType=VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO,.queueCreateInfoCount=1,
  .pQueueCreateInfos=&queue};
 VK_TRY(vkCreateDevice(c->physical,&device,NULL,&c->device));
 vkGetDeviceQueue(c->device,family,0,&c->queue);
 vkGetPhysicalDeviceMemoryProperties(c->physical,&c->memory);
 if(make_buffer(c,0,PIXELS*4u,true,false)<0 ||
    make_buffer(c,1,PIXELS*4u,false,false)<0 ||
    make_buffer(c,2,PIXELS*4u,false,false)<0 ||
    make_buffer(c,3,OUTPUT_BYTES,true,true)<0 ||
    make_buffer(c,4,PARAM_WORDS*4u,true,false)<0)goto fail;
 VkDescriptorSetLayoutBinding bindings[BUFFER_COUNT];
 for(unsigned int i=0;i<BUFFER_COUNT;i++)bindings[i]=(VkDescriptorSetLayoutBinding){
  .binding=i,.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,.descriptorCount=1,.stageFlags=VK_SHADER_STAGE_COMPUTE_BIT};
 VkDescriptorSetLayoutCreateInfo descriptors={.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO,
  .bindingCount=BUFFER_COUNT,.pBindings=bindings};
 VK_TRY(vkCreateDescriptorSetLayout(c->device,&descriptors,NULL,&c->descriptors));
 VkDescriptorPoolSize pool_size={.type=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,.descriptorCount=BUFFER_COUNT};
 VkDescriptorPoolCreateInfo pool={.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO,
  .maxSets=1,.poolSizeCount=1,.pPoolSizes=&pool_size};
 VK_TRY(vkCreateDescriptorPool(c->device,&pool,NULL,&c->descriptor_pool));
 VkDescriptorSetAllocateInfo allocate={.sType=VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO,
  .descriptorPool=c->descriptor_pool,.descriptorSetCount=1,.pSetLayouts=&c->descriptors};
 VK_TRY(vkAllocateDescriptorSets(c->device,&allocate,&c->descriptor_set));
 VkDescriptorBufferInfo buffer_infos[BUFFER_COUNT];
 VkWriteDescriptorSet writes[BUFFER_COUNT];
 for(unsigned int i=0;i<BUFFER_COUNT;i++) {
  buffer_infos[i]=(VkDescriptorBufferInfo){.buffer=c->buffers[i].buffer,.offset=0,.range=c->buffers[i].size};
  writes[i]=(VkWriteDescriptorSet){.sType=VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET,.dstSet=c->descriptor_set,
   .dstBinding=i,.descriptorCount=1,.descriptorType=VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,.pBufferInfo=&buffer_infos[i]};
 }
 vkUpdateDescriptorSets(c->device,BUFFER_COUNT,writes,0,NULL);
 VkPipelineLayoutCreateInfo layout={.sType=VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO,
  .setLayoutCount=1,.pSetLayouts=&c->descriptors};
 VK_TRY(vkCreatePipelineLayout(c->device,&layout,NULL,&c->layout));
 const uint32_t *shaders[]={temporal_spv,spatial_spv,demosaic_spv};
 const size_t lengths[]={sizeof(temporal_spv),sizeof(spatial_spv),sizeof(demosaic_spv)};
 for(unsigned int i=0;i<3;i++) {
  VkShaderModule module;
  VkShaderModuleCreateInfo shader={.sType=VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO,
   .codeSize=lengths[i],.pCode=shaders[i]};
  VK_TRY(vkCreateShaderModule(c->device,&shader,NULL,&module));
  VkComputePipelineCreateInfo pipeline={.sType=VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
   .stage={.sType=VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,.stage=VK_SHADER_STAGE_COMPUTE_BIT,
    .module=module,.pName="main"},.layout=c->layout,.basePipelineIndex=-1};
  result=vkCreateComputePipelines(c->device,VK_NULL_HANDLE,1,&pipeline,NULL,&c->pipelines[i]);
  vkDestroyShaderModule(c->device,module,NULL);
  if(checked(result,"create compute pipeline")<0)goto fail;
 }
 VkCommandPoolCreateInfo commands={.sType=VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,.queueFamilyIndex=family};
 VK_TRY(vkCreateCommandPool(c->device,&commands,NULL,&c->command_pool));
 VkCommandBufferAllocateInfo command_buffer={.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
  .commandPool=c->command_pool,.level=VK_COMMAND_BUFFER_LEVEL_PRIMARY,.commandBufferCount=1};
 VK_TRY(vkAllocateCommandBuffers(c->device,&command_buffer,&c->commands));
 VkCommandBufferBeginInfo begin={.sType=VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
 VK_TRY(vkBeginCommandBuffer(c->commands,&begin));
 VkMemoryBarrier host_to_gpu={.sType=VK_STRUCTURE_TYPE_MEMORY_BARRIER,
  .srcAccessMask=VK_ACCESS_HOST_WRITE_BIT,.dstAccessMask=VK_ACCESS_SHADER_READ_BIT};
 vkCmdPipelineBarrier(c->commands,VK_PIPELINE_STAGE_HOST_BIT,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
  0,1,&host_to_gpu,0,NULL,0,NULL);
 vkCmdBindDescriptorSets(c->commands,VK_PIPELINE_BIND_POINT_COMPUTE,c->layout,0,1,&c->descriptor_set,0,NULL);
 const uint32_t groups[][2]={{160,100},{80,100},{80,90}};
 for(unsigned int i=0;i<3;i++) {
  vkCmdBindPipeline(c->commands,VK_PIPELINE_BIND_POINT_COMPUTE,c->pipelines[i]);
  vkCmdDispatch(c->commands,groups[i][0],groups[i][1],1);
  VkMemoryBarrier barrier={.sType=VK_STRUCTURE_TYPE_MEMORY_BARRIER,.srcAccessMask=VK_ACCESS_SHADER_WRITE_BIT,
   .dstAccessMask=i==2?VK_ACCESS_HOST_READ_BIT:VK_ACCESS_SHADER_READ_BIT};
  vkCmdPipelineBarrier(c->commands,VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
   i==2?VK_PIPELINE_STAGE_HOST_BIT:VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,0,1,&barrier,0,NULL,0,NULL);
 }
 VK_TRY(vkEndCommandBuffer(c->commands));
 VkFenceCreateInfo fence={.sType=VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
 VK_TRY(vkCreateFence(c->device,&fence,NULL,&c->fence));
 /* Warm shader execution before capture starts; do not drop real DMA frames
  * while the driver finishes any deferred compilation.
  */
 memset(c->buffers[0].mapped,0,(size_t)c->buffers[0].size);
 memset(c->buffers[4].mapped,0,(size_t)c->buffers[4].size);
 if(dispatch(c)<0)goto fail;
 fprintf(stderr,"ipu4-gpu: %s via Vulkan (C); shared-memory buffers\n",properties.deviceName);
 return c;
fail:
 ipu4_gpu_destroy(c);
 return NULL;
}

int ipu4_gpu_process(void *handle,const uint16_t *current,const uint16_t *previous,
 const uint32_t *params,uint8_t *output)
{
 struct context *c=handle;
 if(!c || !current || !previous || !params || !output)return -1;
 memcpy(c->buffers[0].mapped,current,PIXELS*2u);
 memcpy((uint8_t *)c->buffers[0].mapped+PIXELS*2u,previous,PIXELS*2u);
 memcpy(c->buffers[4].mapped,params,PARAM_WORDS*4u);
 if(dispatch(c)<0)return -1;
 memcpy(output,c->buffers[3].mapped,OUTPUT_BYTES);
 return 0;
}

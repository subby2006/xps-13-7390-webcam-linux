// SPDX-License-Identifier: GPL-2.0
/* IPU4P RAW10 -> YUYV relay. The sensor runs only while clients stream.
 * v4l2loopback's client-usage events keep ordinary webcam applications supported.
 * Full-resolution BGGR demosaicing is center-cropped to 1280x720; tested exposure limits are retained.
 */
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <math.h>
#include <poll.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>
#include "gpu-backend.h"

#define IN_W 1280
#define IN_H 800
#define IN_STRIDE 1600
#define OUT_W IN_W
#define OUT_H 720
#define CROP_Y ((IN_H - OUT_H) / 2)
#define PAD 2
#define PW (IN_W + 2 * PAD)
#define PH (IN_H + 2 * PAD)
#define N_BUFS 4
#define BAD_FRAME_LIMIT 12
#define IDLE_MS 2000
#define HEARTBEAT_MS 100
#define RETRY_MS 1000
#define FIRST_FRAME_MS 2000
#define FRAME_TIMEOUT_MS 2000
#define MAX_FAILURES 3
#define BLACK_LEVEL 64
#define AE_TARGET 340.0
#define AE_TOL 0.15
#define GAIN_MIN 256
/* 0x2000 produced near-black frames on this sensor; stay below 0x1000. */
#define GAIN_MAX 3968
#define DGAIN_MIN 1024
#define DGAIN_MAX 4096
#define EXP_MIN 4
#define EXP_MAX 888
#define CLIENT_USAGE_EVENT (V4L2_EVENT_PRIVATE_START + 0x08E00000 + 1)

static volatile sig_atomic_t stopping;
static struct gpu_backend *gpu;
static bool gpu_failed;
static uint16_t bayer[IN_H][IN_W];
static uint16_t previous_raw[IN_H][IN_W], padded_raw[PH][PW];
static bool denoise_enabled = true;
static unsigned int noise_sigma[4] = { 2, 2, 2, 2 };
static uint16_t range_weight[4][1024];
static int32_t linear_bayer[PH][PW];
static uint8_t red_lut[1024], green_lut[1024], blue_lut[1024];
static uint8_t yuyv[OUT_H][OUT_W * 2];
static uint8_t gamma_lut[1024];

static void stop_signal(int sig) { (void)sig; stopping = 1; }
static int64_t now_ms(void)
{
 struct timespec t;
 clock_gettime(CLOCK_MONOTONIC, &t);
 return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}
static int xioctl(int fd, unsigned long request, void *arg)
{
 int r;
 do { r = ioctl(fd, request, arg); } while (r < 0 && errno == EINTR && !stopping);
 return r;
}
static int set_ctrl(int fd, unsigned int id, int value)
{
 struct v4l2_control c = { .id = id, .value = value };
 return xioctl(fd, VIDIOC_S_CTRL, &c);
}
static int open_sensor_subdev(void)
{
 for (int i = 0; i < 32; i++) {
  char path[64];
  struct v4l2_queryctrl q = { .id = V4L2_CID_ANALOGUE_GAIN };
  snprintf(path, sizeof(path), "/dev/v4l-subdev%d", i);
  int fd = open(path, O_RDWR | O_CLOEXEC);
  if (fd < 0) continue;
  if (xioctl(fd, VIDIOC_QUERYCTRL, &q) == 0) return fd;
  close(fd);
 }
 return -1;
}
static void build_gamma(void)
{
 for (unsigned int i = 0; i < 1024; i++) {
  double linear = fmin(1.0, (double)i / (1023 - BLACK_LEVEL));
  double srgb = linear <= 0.0031308 ? 12.92 * linear :
                1.055 * pow(linear, 1.0 / 2.4) - 0.055;
  gamma_lut[i] = (uint8_t)lround(srgb * 255.0);
 }
}
static double display_value(double value)
{
 if (value <= 0) return 0;
 if (value >= 1023) return 255;
 return gamma_lut[(unsigned int)value];
}
struct buf { void *start; size_t length; };
struct capture {
 int fd, sensor;
 unsigned int mapped;
 bool streaming;
 bool pair_pending;
 uint32_t pair_sequence;
 struct buf bufs[N_BUFS];
 int expo, gain, dgain;
 double wb_r, wb_b;
 unsigned int bad_frames;
 uint64_t frames, raw_frames;
};
static void ae_next(double luma, int *expo, int *gain, int *dgain)
{
	double err = luma > 1.0 ? AE_TARGET / luma : 4.0;
	double want;
	int ne, ng, nd;

	if (err <= 1.0 + AE_TOL && err >= 1.0 - AE_TOL)
		return;
	want = (double)*expo * *gain * *dgain / DGAIN_MIN * sqrt(err);
	ne = (int)(want / GAIN_MIN);
	if (ne < EXP_MIN) ne = EXP_MIN;
	if (ne > EXP_MAX) ne = EXP_MAX;
	ng = (int)(want / ne);
	if (ng < GAIN_MIN) ng = GAIN_MIN;
	if (ng > GAIN_MAX) ng = GAIN_MAX;
	nd = (int)(want * DGAIN_MIN / ((double)ne * ng));
	if (nd < DGAIN_MIN) nd = DGAIN_MIN;
	if (nd > DGAIN_MAX) nd = DGAIN_MAX;
	*expo = ne;
	*gain = ng;
	*dgain = nd;
}

static void capture_close(struct capture *c)
{
 c->pair_pending = false;
 gpu_backend_close(gpu); gpu=NULL;
 if (c->fd >= 0 && c->streaming) {
  enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  xioctl(c->fd, VIDIOC_STREAMOFF, &type);
 }
 c->streaming = false;
 for (unsigned int i = 0; i < c->mapped; i++)
  munmap(c->bufs[i].start, c->bufs[i].length);
 c->mapped = 0;
 if (c->fd >= 0) close(c->fd);
 if (c->sensor >= 0) close(c->sensor);
 c->fd = c->sensor = -1;
}
static int capture_open(struct capture *c, const char *path)
{
 c->bad_frames = 0;
 c->pair_pending = false;
 c->frames = c->raw_frames = 0;
 c->fd = open(path, O_RDWR | O_NONBLOCK | O_CLOEXEC);
 if (c->fd < 0) goto fail;
 struct v4l2_format format = { .type = V4L2_BUF_TYPE_VIDEO_CAPTURE };
 format.fmt.pix.width = IN_W;
 format.fmt.pix.height = IN_H;
 format.fmt.pix.pixelformat = v4l2_fourcc('p','B','A','A');
 format.fmt.pix.field = V4L2_FIELD_NONE;
 if (xioctl(c->fd, VIDIOC_S_FMT, &format) < 0) goto fail;
 if (format.fmt.pix.width != IN_W || format.fmt.pix.height != IN_H ||
     format.fmt.pix.pixelformat != v4l2_fourcc('p','B','A','A') ||
     format.fmt.pix.bytesperline != IN_STRIDE) { errno = EINVAL; goto fail; }
 c->sensor = open_sensor_subdev();
 if (c->sensor < 0) { errno = ENODEV; goto fail; }
 if (set_ctrl(c->sensor, V4L2_CID_EXPOSURE, c->expo) < 0 ||
     set_ctrl(c->sensor, V4L2_CID_ANALOGUE_GAIN, c->gain) < 0 ||
     set_ctrl(c->sensor, V4L2_CID_DIGITAL_GAIN, c->dgain) < 0) goto fail;
 struct v4l2_requestbuffers request = {
  .count = N_BUFS, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
 };
 if (xioctl(c->fd, VIDIOC_REQBUFS, &request) < 0) goto fail;
 if (!request.count || request.count > N_BUFS) { errno = EINVAL; goto fail; }
 for (unsigned int i = 0; i < request.count; i++) {
  struct v4l2_buffer buffer = {
   .index = i, .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
  };
  if (xioctl(c->fd, VIDIOC_QUERYBUF, &buffer) < 0) goto fail;
  if (buffer.length < IN_STRIDE * IN_H) { errno = EINVAL; goto fail; }
  void *data = mmap(NULL, buffer.length, PROT_READ | PROT_WRITE,
                    MAP_SHARED, c->fd, buffer.m.offset);
  if (data == MAP_FAILED) goto fail;
  c->bufs[i] = (struct buf){ data, buffer.length };
  c->mapped++;
  if (xioctl(c->fd, VIDIOC_QBUF, &buffer) < 0) goto fail;
 }
 if (!gpu_failed) gpu=gpu_backend_open();
 enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
 if (xioctl(c->fd, VIDIOC_STREAMON, &type) < 0) goto fail;
 c->streaming = true;
 return 0;
fail:
 perror("start sensor");
 capture_close(c);
 return -1;
}
static int write_frame(int fd, const void *data, size_t length)
{
 ssize_t n;
 do { n = write(fd, data, length); } while (n < 0 && errno == EINTR && !stopping);
 if (n == (ssize_t)length) return 0;
 if (n >= 0) errno = EIO;
 return -1;
}
static int write_black(int fd)
{
 for (unsigned int i = 0; i < sizeof(yuyv); i += 2) {
  ((uint8_t *)yuyv)[i] = 16;
  ((uint8_t *)yuyv)[i + 1] = 128;
 }
 return write_frame(fd, yuyv, sizeof(yuyv));
}
static int read_usage(int fd, bool *readers)
{
 for (;;) {
  struct v4l2_event event = {};
  if (xioctl(fd, VIDIOC_DQEVENT, &event) < 0)
   /* V4L2's nonblocking event dequeue uses ENOENT for an empty queue. */
   return errno == EAGAIN || errno == ENOENT ? 0 : -1;
  if (event.type == CLIENT_USAGE_EVENT) {
   uint32_t count;
   memcpy(&count, event.u.data, sizeof(count));
   *readers = count != 0;
  }
 }
}
/* Malvar-He-Cutler 5x5 gradient-corrected demosaic, coefficients scaled by 16.
 * Based on the GPL-2.0 demosaic in tcbcie's 46859d7, adapted to the existing
 * relay. Noise is filtered in linear Bayer space before interpolation/gamma.
 */
_Static_assert(OUT_W == IN_W && OUT_W % 2 == 0, "YUYV requires pixel pairs");
_Static_assert(CROP_Y % 2 == 0 && CROP_Y + OUT_H <= IN_H, "Preserve Bayer phase");
static int clamp_linear(int value)
{
 return value < 0 ? 0 : value > 1023 ? 1023 : value;
}
#define P(dy, dx) p[(dy) * PW + (dx)]
static inline int green_at_rb(const int32_t *p)
{
 return clamp_linear((8 * P(0,0) + 4 * (P(-1,0)+P(1,0)+P(0,-1)+P(0,1))
                      - 2 * (P(-2,0)+P(2,0)+P(0,-2)+P(0,2))) / 16);
}
static inline int opposite_at_rb(const int32_t *p)
{
 return clamp_linear((12 * P(0,0) + 4 * (P(-1,-1)+P(-1,1)+P(1,-1)+P(1,1))
                       - 3 * (P(-2,0)+P(2,0)+P(0,-2)+P(0,2))) / 16);
}
static inline int horizontal_at_g(const int32_t *p)
{
 return clamp_linear((10 * P(0,0) + 8 * (P(0,-1)+P(0,1))
                       - 2 * (P(0,-2)+P(0,2))
                       - 2 * (P(-1,-1)+P(-1,1)+P(1,-1)+P(1,1))
                       + P(-2,0)+P(2,0)) / 16);
}
static inline int vertical_at_g(const int32_t *p)
{
 return clamp_linear((10 * P(0,0) + 8 * (P(-1,0)+P(1,0))
                       - 2 * (P(-2,0)+P(2,0))
                       - 2 * (P(-1,-1)+P(-1,1)+P(1,-1)+P(1,1))
                       + P(0,-2)+P(0,2)) / 16);
}
#undef P
/* Adjacent 60 Hz sensor frames provide a short, nonrecursive temporal pair.
 * Estimate noise independently for all four CFA phases from their median
 * absolute frame difference (median ~= 0.954 * single-frame Gaussian sigma).
 * Tile and pixel gates leave moving edges on the newest frame. No history
 * survives a stream restart, invalid frame, or sequence discontinuity.
 */
static void estimate_noise(void)
{
 unsigned int hist[4][1024] = {}, count[4] = {};
 for (int y=CROP_Y;y<CROP_Y+OUT_H;y+=8)
  for (int x=0;x<IN_W;x+=8)
   for (int dy=0;dy<2;dy++) for (int dx=0;dx<2;dx++) {
    int phase=dy*2+dx, a=bayer[y+dy][x+dx], b=previous_raw[y+dy][x+dx];
    if (a>=1000 || b>=1000) continue;
    hist[phase][abs(a-b)]++; count[phase]++;
   }
 for (int p=0;p<4;p++) {
  unsigned int median=0, total=0;
  while (median<1023 && total+hist[p][median]<(count[p]+1)/2)
   total+=hist[p][median++];
  unsigned int sigma=(median*105+50)/100;
  noise_sigma[p]=sigma<2 ? 2 : sigma>32 ? 32 : sigma;
  /* The spatial stage follows the pair average; use a conservative 0.85
   * sigma rather than assuming every pixel passed the temporal gate.
   */
  int threshold=(int)(noise_sigma[p]*255/100+3), t2=threshold*threshold;
  for (int d=0;d<1024;d++)
   range_weight[p][d]=d>=threshold ? 0 : (uint16_t)((t2-d*d)*256/t2);
 }
}
static void apply_temporal(void)
{
 unsigned int mean_sigma=(noise_sigma[0]+noise_sigma[1]+noise_sigma[2]+noise_sigma[3]+2)/4;
 for (int ty=0;ty<IN_H;ty+=8) for (int tx=0;tx<IN_W;tx+=8) {
  unsigned int difference=0;
  for (int y=ty;y<ty+8;y++) for (int x=tx;x<tx+8;x++)
   difference+=abs((int)bayer[y][x]-previous_raw[y][x]);
  if (difference>64*(2*mean_sigma+3)) continue;
  for (int y=ty;y<ty+8;y++) for (int x=tx;x<tx+8;x++) {
   unsigned int phase=(y&1)*2+(x&1), a=bayer[y][x], b=previous_raw[y][x];
   if ((unsigned int)abs((int)a-(int)b)<=3*noise_sigma[phase]+4)
    bayer[y][x]=(a+b+1)/2;
  }
 }
}
static bool temporal_pair(struct capture *c, uint32_t sequence)
{
 if (!c->pair_pending || sequence-c->pair_sequence!=1) {
  memcpy(previous_raw,bayer,sizeof(bayer));
  c->pair_pending=true; c->pair_sequence=sequence;
  return false;
 }
 c->pair_pending=false;
 if (!denoise_enabled) return true;
 estimate_noise();
 if (!gpu) apply_temporal();
 return true;
}
static void prepare_color_luts(double wb_r,double wb_b)
{
 for(int i=0;i<1024;i++) {
  red_lut[i]=(uint8_t)display_value(i*wb_r);
  green_lut[i]=(uint8_t)display_value(i);
  blue_lut[i]=(uint8_t)display_value(i*wb_b);
 }
}
static void prepare_linear(double wb_r, double wb_b)
{
 if (denoise_enabled) {
  for (int y=0;y<IN_H;y++) {
   uint16_t *d=padded_raw[y+PAD]+PAD;
   memcpy(d,bayer[y],sizeof(bayer[y]));
   d[-1]=d[1]; d[-2]=d[2]; d[IN_W]=d[IN_W-2]; d[IN_W+1]=d[IN_W-3];
  }
  for (int i=1;i<=PAD;i++) {
   memcpy(padded_raw[PAD-i],padded_raw[PAD+i],sizeof(padded_raw[0]));
   memcpy(padded_raw[PAD+IN_H-1+i],padded_raw[PAD+IN_H-1-i],sizeof(padded_raw[0]));
  }
 }
 for (int y=0;y<IN_H;y++) {
  int32_t *d=linear_bayer[y+PAD]+PAD;
  for (int x=0;x<IN_W;x++) {
   unsigned int value=bayer[y][x];
   if (denoise_enabled) {
    const uint16_t *p=&padded_raw[y+PAD][x+PAD];
    const uint16_t *weights=range_weight[(y&1)*2+(x&1)];
    unsigned int sum=1024*value, total=1024;
    /* Same-color offsets preserve the BGGR mosaic and image dimensions.
     * Bilateral range weights stop smoothing across contrasting edges.
     */
#define ADD_NEIGHBOR(dy,dx,spatial) do { \
 unsigned int v=p[(dy)*PW+(dx)]; \
 unsigned int w=weights[abs((int)v-(int)value)]*(spatial); \
 sum+=w*v; total+=w; \
} while (0)
    ADD_NEIGHBOR(-2,-2,1); ADD_NEIGHBOR(-2,0,2); ADD_NEIGHBOR(-2,2,1);
    ADD_NEIGHBOR(0,-2,2); ADD_NEIGHBOR(0,2,2);
    ADD_NEIGHBOR(2,-2,1); ADD_NEIGHBOR(2,0,2); ADD_NEIGHBOR(2,2,1);
#undef ADD_NEIGHBOR
    value=(sum+total/2)/total;
   }
   d[x]=value>BLACK_LEVEL ? value-BLACK_LEVEL : 0;
  }
  /* Reflect across the edge while preserving the BGGR parity. */
  d[-1]=d[1]; d[-2]=d[2]; d[IN_W]=d[IN_W-2]; d[IN_W+1]=d[IN_W-3];
 }
 for(int i=1;i<=PAD;i++) {
  memcpy(linear_bayer[PAD-i],linear_bayer[PAD+i],sizeof(linear_bayer[0]));
  memcpy(linear_bayer[PAD+IN_H-1+i],linear_bayer[PAD+IN_H-1-i],sizeof(linear_bayer[0]));
 }
 prepare_color_luts(wb_r,wb_b);
}
static void put_pair(uint8_t *d,int r0,int g0,int b0,int r1,int g1,int b1)
{
 int R0=red_lut[r0],G0=green_lut[g0],B0=blue_lut[b0];
 int R1=red_lut[r1],G1=green_lut[g1],B1=blue_lut[b1];
 int rs=R0+R1,gs=G0+G1,bs=B0+B1;
 d[0]=((66*R0+129*G0+25*B0+128)>>8)+16;
 d[1]=(-38*rs-74*gs+112*bs+(128<<9)+256)>>9;
 d[2]=((66*R1+129*G1+25*B1+128)>>8)+16;
 d[3]=(112*rs-94*gs-18*bs+(128<<9)+256)>>9;
}
static void render_720p(double wb_r,double wb_b)
{
 prepare_linear(wb_r,wb_b);
 for(int y=0;y<OUT_H;y+=2) {
  uint8_t *d0=yuyv[y],*d1=yuyv[y+1];
  for(int x=0;x<OUT_W;x+=2) {
   const int32_t *pb=&linear_bayer[y+CROP_Y+PAD][x+PAD];
   const int32_t *pgb=pb+1,*pgr=pb+PW,*pr=pb+PW+1;
   put_pair(d0+2*x,opposite_at_rb(pb),green_at_rb(pb),pb[0],
            vertical_at_g(pgb),pgb[0],horizontal_at_g(pgb));
   put_pair(d1+2*x,horizontal_at_g(pgr),pgr[0],vertical_at_g(pgr),
            pr[0],green_at_rb(pr),opposite_at_rb(pr));
  }
 }
}

static void render_frame(double wb_r,double wb_b)
{
 if (gpu) {
  prepare_color_luts(wb_r,wb_b);
  if (gpu_backend_process(gpu,&bayer[0][0],&previous_raw[0][0],noise_sigma,
      denoise_enabled,range_weight,red_lut,green_lut,blue_lut,&yuyv[0][0])==0) return;
  fprintf(stderr,"ipu4-softisp: GPU processing failed; continuing on CPU\n");
  gpu_backend_close(gpu); gpu=NULL; gpu_failed=true;
  if (denoise_enabled) apply_temporal();
 }
 render_720p(wb_r,wb_b);
}

static int process_frame(struct capture *c, int output)
{
 struct v4l2_buffer b = {
  .type = V4L2_BUF_TYPE_VIDEO_CAPTURE, .memory = V4L2_MEMORY_MMAP
 };
 if (xioctl(c->fd, VIDIOC_DQBUF, &b) < 0)
  return errno == EAGAIN ? 0 : -1;
 if (b.index >= c->mapped || b.bytesused < IN_STRIDE * IN_H ||
     b.bytesused > c->bufs[b.index].length) { errno = EIO; return -1; }
 const uint8_t *raw = c->bufs[b.index].start;
 unsigned int ff = 0, samples = 0;
 for (size_t i = 0; i < IN_STRIDE * IN_H; i += 32) { ff += raw[i] == 0xff; samples++; }
 if ((b.flags & V4L2_BUF_FLAG_ERROR) || ff * 100 > samples * 95) {
  c->pair_pending=false;
  /* A saturated scene must be able to recover without restarting at the
   * same exposure forever. Truncated DMA frames are still rejected.
   */
  if (ff * 100 > samples * 95) {
   int ne = c->expo, ng = c->gain, nd = c->dgain;
   ae_next(1023, &ne, &ng, &nd);
   if (set_ctrl(c->sensor, V4L2_CID_EXPOSURE, ne) == 0) c->expo = ne;
   if (set_ctrl(c->sensor, V4L2_CID_ANALOGUE_GAIN, ng) == 0) c->gain = ng;
   if (set_ctrl(c->sensor, V4L2_CID_DIGITAL_GAIN, nd) == 0) c->dgain = nd;
  }
  if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) return -1;
  if (++c->bad_frames >= BAD_FRAME_LIMIT) { errno = EIO; return -1; }
  return 0;
 }
 c->bad_frames = 0;
 c->raw_frames++;
 for(unsigned int y=0;y<IN_H;y++) {
  const uint8_t *line=raw+(size_t)y*IN_STRIDE;
  uint16_t *d=bayer[y];
  for(unsigned int x=0;x<IN_W;x+=4,line+=5) {
   d[x]=(line[0]<<2)|(line[4]&3);
   d[x+1]=(line[1]<<2)|((line[4]>>2)&3);
   d[x+2]=(line[2]<<2)|((line[4]>>4)&3);
   d[x+3]=(line[3]<<2)|((line[4]>>6)&3);
  }
 }
 if (!temporal_pair(c,b.sequence)) {
  if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) return -1;
  return 0;
 }
 double sum_r=0,sum_g=0,sum_b=0,wb_sum_r=0,wb_sum_g=0,wb_sum_b=0;
 unsigned int samples_count=0;
 /* Keep the AE/WB measurement on the same 2x2 Bayer quads as before,
  * but meter the visible crop. Native output has four pixels per quad.
  */
 for(int y=CROP_Y;y<CROP_Y+OUT_H;y+=2) {
  for(int x=0;x<IN_W;x+=2) {
   double r=bayer[y+1][x+1],g=(bayer[y][x+1]+bayer[y+1][x])/2.0,bv=bayer[y][x];
   sum_r+=r;sum_g+=g;sum_b+=bv;samples_count++;
   if(r>BLACK_LEVEL && g>BLACK_LEVEL && bv>BLACK_LEVEL && r<1000 && g<1000 && bv<1000) {
    wb_sum_r+=r-BLACK_LEVEL;wb_sum_g+=g-BLACK_LEVEL;wb_sum_b+=bv-BLACK_LEVEL;
   }
  }
 }
 render_frame(c->wb_r,c->wb_b);
 if (xioctl(c->fd, VIDIOC_QBUF, &b) < 0) return -1;
 if (write_frame(output, yuyv, sizeof(yuyv)) < 0) return -1;
 if (wb_sum_r > 1000 && wb_sum_b > 1000) {
  double tr = fmin(4.0, fmax(0.25, wb_sum_g / wb_sum_r));
  double tb = fmin(4.0, fmax(0.25, wb_sum_g / wb_sum_b));
  c->wb_r += 0.1 * (tr - c->wb_r);
  c->wb_b += 0.1 * (tb - c->wb_b);
 }
 if (++c->frames % 6 == 0 && !getenv("SOFTISP_NO_AE")) {
  double luma = (0.30 * sum_r + 0.55 * sum_g + 0.15 * sum_b) / samples_count;
  int ne = c->expo, ng = c->gain, nd = c->dgain;
  ae_next(luma, &ne, &ng, &nd);
  if (ne != c->expo && set_ctrl(c->sensor, V4L2_CID_EXPOSURE, ne) == 0) c->expo = ne;
  if (ng != c->gain && set_ctrl(c->sensor, V4L2_CID_ANALOGUE_GAIN, ng) == 0) c->gain = ng;
  if (nd != c->dgain && set_ctrl(c->sensor, V4L2_CID_DIGITAL_GAIN, nd) == 0) c->dgain = nd;
 }
 return 1;
}
int main(int argc, char **argv)
{
 const char *input = argc > 1 ? argv[1] : "/dev/video-ipu4-raw";
 const char *output = argc > 2 ? argv[2] : "/dev/video57";
 struct capture c = { .fd = -1, .sensor = -1, .expo = EXP_MAX,
  .gain = 1024, .dgain = DGAIN_MIN, .wb_r = 1, .wb_b = 1 };
 int out_fd = open(output, O_RDWR | O_NONBLOCK | O_CLOEXEC);
 int result = 1;
 if (out_fd < 0) { perror(output); return 1; }
 struct sigaction action = { .sa_handler = stop_signal };
 sigemptyset(&action.sa_mask);
 sigaction(SIGTERM, &action, NULL);
 sigaction(SIGINT, &action, NULL);
 build_gamma();
 const char *nr=getenv("SOFTISP_DENOISE");
 denoise_enabled=!nr || strcmp(nr,"0")!=0;
 struct v4l2_format format = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
 format.fmt.pix.width = OUT_W;
 format.fmt.pix.height = OUT_H;
 format.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
 format.fmt.pix.field = V4L2_FIELD_NONE;
 format.fmt.pix.bytesperline = OUT_W * 2;
 format.fmt.pix.sizeimage = OUT_W * OUT_H * 2;
 if (xioctl(out_fd, VIDIOC_S_FMT, &format) < 0) { perror("output format"); goto done; }
 struct v4l2_streamparm parm = { .type = V4L2_BUF_TYPE_VIDEO_OUTPUT };
 parm.parm.output.timeperframe = (struct v4l2_fract){ 1, 30 };
 if (xioctl(out_fd, VIDIOC_S_PARM, &parm) < 0) { perror("output frame rate"); goto done; }
 struct v4l2_event_subscription sub = {
  .type = CLIENT_USAGE_EVENT, .flags = V4L2_EVENT_SUB_FL_SEND_INITIAL
 };
 if (xioctl(out_fd, VIDIOC_SUBSCRIBE_EVENT, &sub) < 0) { perror("client events"); goto done; }
 if (write_black(out_fd) < 0) { perror("initial black frame"); goto done; }
 bool readers = false;
 int64_t idle_since = 0, retry_at = 0, last_frame = 0;
 unsigned int failures = 0;
 fprintf(stderr, "ipu4-softisp: on demand, %dx%d YUYV; denoise %s; sensor idle\n",
         OUT_W, OUT_H, denoise_enabled ? "on" : "off");
 while (!stopping) {
  if (read_usage(out_fd, &readers) < 0) { perror("client usage"); goto done; }
  int64_t now = now_ms();
  if (readers) idle_since = 0;
  else if (!idle_since) idle_since = now;
  if (c.streaming && !readers && now - idle_since >= IDLE_MS) {
   capture_close(&c);
   fprintf(stderr, "ipu4-softisp: no readers; sensor stopped\n");
   if (write_black(out_fd) < 0) goto done;
  }
  if (readers && !c.streaming && now >= retry_at) {
   if (capture_open(&c, input) < 0) {
    if (++failures >= MAX_FAILURES) goto done;
    retry_at = now_ms() + RETRY_MS;
   } else {
    fprintf(stderr, "ipu4-softisp: reader active; sensor started\n");
    last_frame = now_ms();
   }
  }
  struct pollfd pfd[2] = {
   { .fd = out_fd, .events = POLLPRI },
   { .fd = c.streaming ? c.fd : -1, .events = POLLIN }
  };
  int n = poll(pfd, 2, HEARTBEAT_MS);
  if (n < 0) { if (errno == EINTR) continue; perror("poll"); goto done; }
  if (pfd[0].revents & (POLLERR | POLLHUP | POLLNVAL)) { errno = EIO; goto done; }
  if (pfd[0].revents & POLLPRI) continue;
  if (c.streaming) {
   int r = 0;
   if (pfd[1].revents & POLLIN) r = process_frame(&c, out_fd);
   int timeout = c.frames ? FRAME_TIMEOUT_MS : FIRST_FRAME_MS;
   if (r > 0) { last_frame = now_ms(); if (c.frames >= 300) failures = 0; }
   if (r < 0 || (pfd[1].revents & (POLLERR | POLLHUP | POLLNVAL)) ||
       now_ms() - last_frame >= timeout) {
    fprintf(stderr, "ipu4-softisp: capture failed; closing sensor\n");
    capture_close(&c);
    if (write_black(out_fd) < 0 || ++failures >= MAX_FAILURES) goto done;
    retry_at = now_ms() + RETRY_MS;
   }
  } else {
   /* Only the virtual device gets black heartbeats while idle: no sensor
    * descriptor is open. Fresh timestamps avoid a stale first-frame pause.
    */
   if (write_black(out_fd) < 0) goto done;
  }
 }
 result = 0;
done:
 if (stopping) result = 0;
 capture_close(&c);
 write_black(out_fd);
 close(out_fd);
 return result;
}

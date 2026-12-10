#pragma once
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
enum { M3_FOLLOW_BACKEND_ABI=1, M3_FOLLOW_MAX_BOXES=32, M3_FOLLOW_FEATURES=16 };
typedef struct {
  float cx,cy,width,height,confidence;
  int class_id;
  float feature[M3_FOLLOW_FEATURES];
} M3FollowBox;
typedef struct {
  int width,height,count;
  uint64_t capture_ms;
  M3FollowBox boxes[M3_FOLLOW_MAX_BOXES];
} M3FollowFrame;
int m3_backend_abi(void);
void *m3_backend_create(const char *engine,const char *labels,float confidence,float nms);
void m3_backend_destroy(void *context);
int m3_backend_bgr(void *context,const uint8_t *bgr,int width,int height,uint64_t stamp,M3FollowFrame *out);
int m3_backend_h264(void *context,const uint8_t *data,unsigned size,uint64_t stamp,M3FollowFrame *out);
void m3_backend_reset_decoder(void *context);
const char *m3_backend_error(void *context);
#ifdef __cplusplus
}
#endif

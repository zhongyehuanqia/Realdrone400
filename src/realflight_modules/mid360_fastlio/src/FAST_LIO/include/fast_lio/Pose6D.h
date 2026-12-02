#ifndef FAST_LIO_MESSAGE_POSE6D_H
#define FAST_LIO_MESSAGE_POSE6D_H

// 字段与 msg/Pose6D.msg 一致。common_lib.h 以 <fast_lio/Pose6D.h> 引用，
// 放在 include 下后，消息头还没生成到 devel/include 时也能通过编译。
namespace fast_lio
{

struct Pose6D
{
  double offset_time;
  double acc[3];
  double gyr[3];
  double vel[3];
  double pos[3];
  double rot[9];

  Pose6D()
    : offset_time(0.0), acc{}, gyr{}, vel{}, pos{}, rot{}
  {
  }
};

}  // namespace fast_lio

#endif

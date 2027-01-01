// loggerd's own main would clash with the test's
#define main loggerd_main
#include "system/loggerd/loggerd.cc"
#undef main

#include "common/tests/native_test.h"

namespace {

// one camera's packets through loggerd's real segment logic. nothing is recorded, written counts the frames that
// reach the log
struct Camera {
  RemoteEncoder re;
  EncoderInfo info = main_road_encoder_info;
  std::string name = "cam";
  int written = 0;

  Camera() { info.record = false; info.include_audio = false; }

  void frame(LoggerdState &s, int encoder_segment, bool keyframe = true) {
    MessageBuilder mb;
    auto edata = (mb.initEvent().*(info.init_encode_data_func))();
    edata.setWidth(526);
    edata.setHeight(330);
    edata.initIdx().setSegmentNum(encoder_segment);
    edata.getIdx().setType(cereal::EncodeIndex::Type::QCAMERA_H264);
    edata.getIdx().setFlags(keyframe ? V4L2_BUF_FLAG_KEYFRAME : 0);
    auto bytes = mb.toBytes();
    Message *msg = new Message();
    msg->init((char *)bytes.begin(), bytes.size());
    written += handle_encoder_msg(&s, msg, name, re, info) > 0;
    if (s.max_waiting > 0 && s.ready_to_rotate == s.max_waiting) logger_rotate(&s);
  }
};

void start(LoggerdState &s, Camera &c, int segments) {
  logger_rotate(&s);
  for (int seg = 0; seg <= segments; ++seg) {
    for (int i = 0; i < 5; ++i) c.frame(s, seg);
  }
  CHECK(s.logger.segment() == segments);
}

// drives 0000009e and 0000009f: loggerd rotated alone after a stall, with packets of the old segment still to come
void test_late_packets_after_a_stall() {
  LoggerdState s;
  Camera c;
  start(s, c, 3);
  logger_rotate(&s);
  for (int i = 0; i < 3; ++i) c.frame(s, 3);
  c.written = 0;
  const int ahead = s.logger.segment() + 1 - 4;
  for (int seg = 4; seg < 8; ++seg) {
    for (int i = 0; i < 5; ++i) c.frame(s, seg);
    CHECK(s.logger.segment() == seg + ahead);
  }
  CHECK(c.written >= 4 * 5 - 4);
}

// a longer stall: the encoder is two segments ahead by the time loggerd reads again
void test_two_segments_ahead() {
  LoggerdState s;
  Camera c;
  start(s, c, 3);
  for (int i = 0; i < 5; ++i) c.frame(s, 5);
  CHECK(s.logger.segment() == 5);
  for (int i = 0; i < 5; ++i) c.frame(s, 6);
  CHECK(s.logger.segment() == 6);
}

// encoderd starts over while the cameras' old packets are gone; its first packet may already be from a later segment
void restart_at(int segments, int first) {
  LoggerdState s;
  Camera c;
  start(s, c, segments);
  c.written = 0;
  for (int i = 0; i < 4; ++i) {
    for (int j = 0; j < 5; ++j) c.frame(s, first + i);
    CHECK(s.logger.segment() == segments + i);
  }
  CHECK(c.written >= 4 * 5 - 5);
}

void test_encoderd_restart() {
  restart_at(1, 0);
  restart_at(5, 0);
  restart_at(5, 2);
}

// encoderd's segment started long after loggerd's: loggerd's timer rotates with most of the encoder's segment to come
void test_timer_rotates_mid_segment() {
  LoggerdState s;
  Camera c;
  start(s, c, 3);
  logger_rotate(&s);
  c.written = 0;
  for (int i = 0; i < 20; ++i) c.frame(s, 3);
  CHECK(c.written >= 19);
}

// after a stall one camera still has packets of the old segment, the other one is already on the next
void test_cameras_stay_together() {
  LoggerdState s;
  Camera a, b;
  logger_rotate(&s);
  for (int seg = 0; seg < 3; ++seg) {
    for (int i = 0; i < 5; ++i) { a.frame(s, seg); b.frame(s, seg); }
  }
  logger_rotate(&s);
  b.frame(s, 3);
  a.frame(s, 2);
  for (int seg = 3; seg < 7; ++seg) {
    for (int i = 0; i < 5; ++i) { a.frame(s, seg); b.frame(s, seg); }
    CHECK(a.re.q.empty() && b.re.q.empty());
    CHECK(a.re.current_segment == s.logger.segment() && b.re.current_segment == s.logger.segment());
  }
}

// loggerd starts while encoderd is on a later segment, and one camera's first packet is from the segment after that
void test_late_start() {
  LoggerdState s;
  Camera a, b;
  logger_rotate(&s);
  a.frame(s, 7);
  CHECK(s.logger.segment() == 0 && a.written > 0);
  b.frame(s, 8);
  a.frame(s, 7);
  CHECK(s.logger.segment() == 0 && a.written == 2);
  a.frame(s, 8);
  b.frame(s, 8);
  CHECK(s.logger.segment() == 1 && b.written == 1);
}

// the late packets left after a stall hold no keyframe: the segment's qcamera.ts is closed without one
void test_recorded_segment_without_keyframe() {
  LoggerdState s;
  Camera c;
  c.info = qcam_encoder_info;
  c.info.include_audio = false;
  logger_rotate(&s);
  logger_rotate(&s);
  for (int i = 0; i < 5; ++i) c.frame(s, 0, false);
  CHECK(c.re.writer != nullptr && !c.re.recording);
  c.frame(s, 1, false);
  c.frame(s, 1, false);
  CHECK(s.logger.segment() == 2);
}

}  // namespace

int main() {
  return run_native_test([] {
    test_late_packets_after_a_stall();
    test_two_segments_ahead();
    test_encoderd_restart();
    test_timer_rotates_mid_segment();
    test_cameras_stay_together();
    test_late_start();
    test_recorded_segment_without_keyframe();
  });
}

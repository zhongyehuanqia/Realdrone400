#!/usr/bin/env bash
# RealDrone400 — 机载电脑 / 飞控 时钟同源诊断
#
# 目的：在**不猜**的前提下，判定机载电脑时钟与飞控时钟是否同源，从而决定
#   FAST-LIO 的 common/time_sync_en（config/mid360.yaml:4）该取 true 还是 false，
#   以及是否需要上 chrony + PTP。
#
# 原理：MAVROS 把飞控的 TIMESYNC 结果发布到 /mavros/time_reference。
#   offset = header.stamp - 收到该消息瞬间的本机 ros::Time::now()
#   · offset 长期接近 0 且不漂移 → 两钟同源（mavros 已对齐飞控时间）
#   · offset 恒定但非 0          → 固定偏差，可常数补偿，但重启后会变
#   · offset 持续单向漂移        → 两钟走速不同（晶振不同源），常数补偿必然失效
#
# ⚠️ 测量方法（为什么不在 bash 里用 rostopic echo）：
#   `rostopic echo -n1` 是"启动进程→收一条→打印→退出"的循环，进程启动与退出
#   各需数十毫秒。若在那之后才读 `date +%s.%N`，测到的是"消息时刻 + 进程开销"，
#   而进程开销（10~100 ms）与我们要分辨的 1~5 ms 同量级甚至更大，结论必然错误。
#   因此本脚本用**常驻 rospy 订阅**，在回调内取 rospy.Time.now()，误差为微秒级。
#
# 用法：
#     bash misc/check_clock_sync.sh              # 默认采样 60 s
#     bash misc/check_clock_sync.sh 120          # 采样 120 s
#     bash misc/check_clock_sync.sh 60 /tmp/x.csv
#
# 前置条件：roslaunch mavros px4.launch 已启动且 /mavros/state 的 connected=True。
#
# 退出码：0 = 同源（可用）；1 = 有偏差但可容忍；2 = 不同源（禁止常数换算）；3 = 无法诊断

set -uo pipefail

DURATION="${1:-60}"
CSV="${2:-/tmp/clock_sync_$(date +%Y%m%d_%H%M%S).csv}"

# ---- 判定阈值 ----
OFFSET_OK_MS=5        # 偏移绝对值上限（判定"同源"）
OFFSET_WARN_MS=50     # 偏移绝对值上限（超过则禁止任何常数换算）
DRIFT_OK_MS=2         # 折算到 60 s 的漂移上限（判定"同源"）
DRIFT_WARN_MS=20      # 折算到 60 s 的漂移上限（超过则禁止常数换算）
MIN_SAMPLES=8         # 少于这个样本数不予判定

hr() { printf '%s\n' "------------------------------------------------------------"; }

# ---------- 依赖检查 ----------
if ! command -v python3 >/dev/null 2>&1; then
  echo "错误：缺少 python3。"; exit 3
fi
if ! python3 -c "import rospy" >/dev/null 2>&1; then
  echo "错误：当前环境 import rospy 失败。"
  echo "请先 source 你的工作空间，例如："
  echo "  source ~/real_drone_400/devel/setup.bash"
  exit 3
fi

hr
echo "RealDrone400 时钟同源诊断"
echo "  采样时长 : ${DURATION} s"
echo "  CSV 输出 : ${CSV}"
echo "  判定阈值 : 偏移 <${OFFSET_OK_MS}ms 且 60s 漂移 <${DRIFT_OK_MS}ms → 同源"
echo "             偏移 >${OFFSET_WARN_MS}ms 或 60s 漂移 >${DRIFT_WARN_MS}ms → 禁止常数换算"
hr

# ---------- 采样（常驻订阅，回调内打时间戳） ----------
DURATION="${DURATION}" CSV="${CSV}" MIN_SAMPLES="${MIN_SAMPLES}" \
OFFSET_OK_MS="${OFFSET_OK_MS}" OFFSET_WARN_MS="${OFFSET_WARN_MS}" \
DRIFT_OK_MS="${DRIFT_OK_MS}" DRIFT_WARN_MS="${DRIFT_WARN_MS}" \
python3 - <<'PY'
import os, sys, time

import rospy
from rosgraph_msgs.msg import Clock

duration   = float(os.environ["DURATION"])
csv_path   = os.environ["CSV"]
min_samples= int(os.environ["MIN_SAMPLES"])
OFFSET_OK_MS   = float(os.environ["OFFSET_OK_MS"])
OFFSET_WARN_MS = float(os.environ["OFFSET_WARN_MS"])
DRIFT_OK_MS    = float(os.environ["DRIFT_OK_MS"])
DRIFT_WARN_MS  = float(os.environ["DRIFT_WARN_MS"])

TOPIC = "/mavros/time_reference"

samples = []   # (t_local_mono, header_stamp_sec, offset_ms)
t0_mono = None

def now_mono():
    # 单调时钟：用于计算漂移趋势，不受 NTP 步进影响
    return time.monotonic()

def cb(msg):
    global t0_mono
    t = now_mono()
    if t0_mono is None:
        t0_mono = t
    # header.stamp 为飞控时间（MAVROS 依 TIMESYNC 维护）
    hdr = msg.header.stamp if hasattr(msg, "header") else msg.clock
    stamp = hdr.to_sec()
    local = rospy.Time.now().to_sec()
    offset_ms = (stamp - local) * 1000.0
    samples.append((t, stamp, offset_ms))

print("[1/4] 检查 MAVROS 与飞控连接 ...")
try:
    from mavros_msgs.msg import State
except Exception:
    State = None

connected = None
if State is not None:
    try:
        st = rospy.wait_for_message("/mavros/state", State, timeout=5.0)
        connected = st.connected
        print("  /mavros/state: connected=%s mode=%s" % (st.connected, st.mode))
    except Exception as e:
        print("  警告：读不到 /mavros/state（%s）" % e)
else:
    print("  警告：无 mavros_msgs，跳过连接检查")

print("[2/4] 等待 %s 首条数据 ..." % TOPIC)
sys.stdout.flush()
try:
    rospy.wait_for_message(TOPIC, Clock, timeout=10.0)
except Exception:
    # 有的版本 time_reference 用 std_msgs/Header
    try:
        from std_msgs.msg import Header
        rospy.wait_for_message(TOPIC, Header, timeout=10.0)
    except Exception:
        print("  失败：%s 无数据。" % TOPIC)
        print("")
        print("  可能原因：")
        print("    a) MAVROS 未启动或未连上飞控（TIMESYNC 不会工作）")
        print("    b) 该 mavros 版本未订阅 TIMESYNC 消息")
        print("    c) 飞控未发送 TIMESYNC")
        print("")
        print("  手动验证： rostopic hz %s" % TOPIC)
        sys.exit(3)

print("  有数据，开始采样 ...")
rospy.init_node("clock_sync_diag", anonymous=True, disable_signals=True)
from std_msgs.msg import Header
sub = rospy.Subscriber(TOPIC, Header, cb, queue_size=200)

print("[3/4] 采样 %g s（Ctrl-C 可提前结束）..." % duration)
sys.stdout.flush()

t_begin = now_mono()
last_print = 0
try:
    while not rospy.is_shutdown():
        time.sleep(0.02)
        el = now_mono() - t_begin
        if len(samples) and len(samples) % 10 == 0 and len(samples) != last_print:
            last_print = len(samples)
            n, s, off = samples[-1]
            drift = off - samples[0][2]
            print("  [%3d] t=%6.1fs  offset=%+8.2f ms  drift=%+7.2f ms" % (len(samples), el, off, drift))
            sys.stdout.flush()
        if el >= duration:
            break
except KeyboardInterrupt:
    pass
finally:
    sub.unregister()

hr = "-" * 60
print(hr)
print("[4/4] 统计与判定（样本数 %d）" % len(samples))

if len(samples) < min_samples:
    print("  错误：样本数 %d < %d，无法判定。" % (len(samples), min_samples))
    print("  请确认发布频率：rostopic hz %s" % TOPIC)
    print("  并延长采样：bash $0 %d" % (duration * 2))
    sys.exit(3)

offsets = [s[2] for s in samples]
n = len(offsets)
mean = sum(offsets) / n
mn, mx = min(offsets), max(offsets)
var = sum((o - mean) ** 2 for o in offsets) / n
sd = var ** 0.5

span = samples[-1][0] - samples[0][0]
if span <= 0:
    span = 1.0
drift = offsets[-1] - offsets[0]
drift60 = drift * 60.0 / span

print("  平均偏移       : %+.3f ms   (|均值| = %.3f ms)" % (mean, abs(mean)))
print("  偏移范围       : %+.3f .. %+.3f ms" % (mn, mx))
print("  偏移标准差     : %.3f ms" % sd)
print("  实测漂移       : %+.3f ms  (跨度 %.1f s)" % (drift, span))
print("  折算 60 s 漂移 : %+.3f ms   (|漂移| = %.3f ms)" % (drift60, abs(drift60)))
print("")

with open(csv_path, "w") as f:
    f.write("idx,t_mono,stamp_sec,offset_ms\n")
    for i, (t, s, o) in enumerate(samples):
        f.write("%d,%.6f,%.9f,%.3f\n" % (i, t, s, o))
print("  明细已写入     : %s" % csv_path)
print(hr)
print("判定结果：")

a, d = abs(mean), abs(drift60)
if a < OFFSET_OK_MS and d < DRIFT_OK_MS:
    print("  ✅ 同源（SYNCED）")
    print("     偏移 %.3f ms < %d ms，且 60 s 漂移 %.3f ms < %d ms。" % (a, OFFSET_OK_MS, d, DRIFT_OK_MS))
    print("")
    print("  → config/mid360.yaml:4  common/time_sync_en : false")
    print("    （保持 false：雷达与 IMU 共用本机时钟，FAST-LIO 内部同步成立；")
    print("      time_offset_lidar_to_imu 仍需按清单 2.3 用 LI-Init 标一次）")
    print("  → 无需 chrony + PTP。")
    print("  → /Odom_high_freq 与 /position_cmd 的时间戳可直接与飞控数据混用。")
    code = 0
elif a > OFFSET_WARN_MS or d > DRIFT_WARN_MS:
    print("  ❌ 不同源（UNSYNCED）—— 禁止任何常数换算")
    print("     偏移 %.3f ms 或 60 s 漂移 %.3f ms 超出可容忍范围" % (a, d))
    print("     （阈值：偏移 >%d ms 或 漂移 >%d ms）。" % (OFFSET_WARN_MS, DRIFT_WARN_MS))
    print("")
    print("  → config/mid360.yaml:4  common/time_sync_en : true")
    print("    （仅在确实上不了 PTP 时才用 true 的自估同步；优先做下一步）")
    print("  → 必须上 chrony + PTP：机载电脑设为 PTP slave、MID360 设为 PTP master，")
    print("    或给两者共同 PPS 源。上完 PTP 后重跑本脚本复测。")
    print("  → 在那之前，不要依赖跨机时间换算（详见清单 2.2 与第 6 节）。")
    code = 2
else:
    print("  ⚠️ 有偏差但可容忍（MARGINAL）")
    print("     偏移 %.3f ms，60 s 漂移 %.3f ms，落在两阈值之间。" % (a, d))
    print("")
    print("  → config/mid360.yaml:4  common/time_sync_en : false（暂保持）")
    print("  → 建议先上 chrony（软件 NTP 即可，不一定要 PTP），再重跑复测。")
    print("  → 复测通过前，避免 >60 s 依赖跨机时间戳的换算。")
    code = 1

print(hr)
print("参考：如何解读")
print("  · 偏移小、漂移小    → 两钟同源，可用。")
print("  · 偏移恒定非零      → 固定偏差，可常数补偿，但设备重启后偏差会变，不推荐依赖。")
print("  · 偏移持续单向增大  → 两钟走速不同（晶振不同源），常数补偿**必然**随时间失效。")
print("  · 偏移锯齿/跳变     → NTP 在步进校正，步进瞬间时间戳会回跳，最危险。")
print("")
print("退出码：0=同源  1=勉强  2=不同源  3=无法诊断")
sys.exit(code)
PY

exit $?

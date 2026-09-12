"""Synthetic ideal follower proving the actual controller consumes the IR join.
No camera accuracy or aircraft dynamics claim. All command outputs are remapped
by the existing harness inside an isolated localhost ROS domain.
"""
import os,signal,subprocess,sys
from pathlib import Path
assert os.environ.get('ROS_DOMAIN_ID')=='199' and os.environ.get('ROS_LOCALHOST_ONLY')=='1'
root=Path(__file__).resolve().parents[2]
build=Path(sys.argv[1])
bypass='--rectangle-bypass' in sys.argv
os.environ['RACING_HANDOFF_IR_RECTANGLE_BYPASS' if bypass else 'RACING_HANDOFF_IR_SUPPLEMENT']='1'
logdir=Path(os.environ.get('RACING_HANDOFF_TEST_OUTPUT','/tmp/ir-mission-handoff'))
logdir.mkdir(parents=True,exist_ok=True)
os.environ['RACING_HANDOFF_TEST_OUTPUT']=str(logdir)
if bypass:
    raise SystemExit(subprocess.run([sys.executable,'-s',str(root/'ros2_ws/src/racing_px4_control/test/verify_remembered_handoff_ros.py')]).returncode)
with (logdir/'join.log').open('w') as log:
    join=subprocess.Popen([str(build/'ros_preview_join'),'--ros-args',
        '-r','baseline:=/perception/gates/detections','-r','supplemental:=/ir_supplemental_preview/candidates',
        '-r','preview_detections:=/perception/gates/preview_detections','-r','target_epoch:=/offboard_mission/target_epoch',
        '-r','reset_counters:=/offboard_mission/reset_counters'],stdout=log,stderr=subprocess.STDOUT)
    try:
        result=subprocess.run([sys.executable,'-s',str(root/'ros2_ws/src/racing_px4_control/test/verify_remembered_handoff_ros.py')])
        assert join.poll() is None,'join process exited'
        raise SystemExit(result.returncode)
    finally:
        join.send_signal(signal.SIGINT)
        try:join.wait(timeout=5)
        except subprocess.TimeoutExpired:join.kill();join.wait()

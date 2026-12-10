"""Evidence for initialization; never alters a pose, TF or factory threshold."""
import math
import time


class LocalizationEvidence:
    def __init__(self, clock=time.monotonic):
        self.clock=clock;self.tf_sequence=0;self.tf_seen=-1e9
        self.status_seen=-1e9;self.stable=0;self.last_status={}
        self.initial_barrier=0;self.initial_requested=False;self.initial_key=None

    def initial_requested_now(self,key=None):
        if key is not None and key==self.initial_key:return False
        self.initial_key=key
        self.initial_barrier=self.tf_sequence;self.initial_requested=True
        self.stable=0;self.status_seen=-1e9
        return True

    def tf_received(self):
        self.tf_sequence+=1;self.tf_seen=self.clock()

    def matching_received(self, converged, error, inlier_fraction):
        self.status_seen=self.clock()
        valid=(bool(converged) and math.isfinite(error) and error>=0
               and math.isfinite(inlier_fraction) and 0<inlier_fraction<=1)
        self.stable=self.stable+1 if valid else 0
        self.last_status=dict(has_converged=bool(converged),matching_error=error if math.isfinite(error) else None,
                              inlier_fraction=inlier_fraction if math.isfinite(inlier_fraction) else None)

    def snapshot(self):
        fresh_tf=self.clock()-self.tf_seen<1.5
        fresh_status=self.clock()-self.status_seen<1.5
        after_initial=not self.initial_requested or self.tf_sequence>self.initial_barrier
        ready=fresh_tf and fresh_status and after_initial and self.stable>=5
        why=('等待原厂 map → base_link 定位 TF' if not fresh_tf else
             '等待原厂 NDT 匹配状态' if not fresh_status else
             '原厂 NDT 尚未确认收敛，请检查初值与点云对齐' if self.stable<5 else
             '等待初始位姿之后的新定位 TF' if not after_initial else '原厂 NDT 定位已确认')
        return dict(ready=ready,reason=why,tf_sequence=self.tf_sequence,stable_samples=self.stable,
                    **self.last_status)


def initial_blocker(state, verified, fresh, busy):
    if not fresh:return '请先连接机器狗，或等待实时状态恢复'
    if state.get('mapping',{}).get('active'):return '建图或地图保存尚未结束'
    if busy:return '请先取消当前导航或巡航'
    if not verified:return '请先核验地图，并加载所选地图'
    if not state.get('factory_runtime'):return state.get('factory_runtime_reason','原厂定位导航尚未运行')
    if not state.get('initialpose_ready',False):return '等待原厂 /initialpose 接收接口'
    return ''


def navigation_blocker(state, verified, fresh, initialized, busy=False):
    reason=initial_blocker(state,verified,fresh,busy)
    if reason:return reason
    if not initialized:return '请先设置初始位姿并等待 NDT 定位确认'
    if not state.get('localization',{}).get('ready'):return state.get('localization',{}).get('reason','等待原厂 NDT 定位确认')
    if not state.get('navigation_active'):return '等待原厂 Nav2 lifecycle active'
    if not state.get('action_ready'):return '等待原厂 NavigateToPose 接口'
    if not state.get('time_synchronized'):return '机载时间尚未确认同步'
    return ''


def sensor_stamp_fresh(stamp_ns, reference_ns, reference_seen, now):
    """Compare sensor clocks with each other, never with Unix wall time."""
    return bool(stamp_ns>0 and reference_ns>0 and now-reference_seen<2
                and abs(stamp_ns-reference_ns)<=2_000_000_000)

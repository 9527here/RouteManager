"""夹持、带载转动和松手持档分别从 PhysX 反馈取证，参数为仿真验收设定。"""
import math
import time
from types import SimpleNamespace
import numpy as np
from scipy.spatial.transform import Rotation

from .protocol import PHYSICS_HZ

OPEN = .040
ANGLE_TOLERANCE = 3.


def ease(u):
    return u*u*u*(10.+u*(-15.+6.*u))


def grasp(state):
    return [state.grasp]


def turn(state):
    return [state.turn]


def released(state):
    return [state.released]


def reset(world, seed):
    rng = np.random.default_rng(seed)
    world.cabinet.reset()
    c = world.cabinet
    initial = c.view.get_dof_position_targets().copy()
    c.view.set_dof_positions(initial, world.ids)
    c.view.set_dof_velocities(initial*0, world.ids)
    c.state = {k:o["default"] for k,o in c.operators.items()}
    q = world.pre + rng.uniform(-.003,.003,6)
    positions = world.home.copy()
    positions[0,world.joints] = q
    world.arm.set_dof_positions(positions,world.ids)
    world.arm.set_dof_velocities(positions*0,world.ids)
    world.command(q, OPEN)
    for _ in range(120):
        obs = world.step()
    if obs["forbidden"] or np.any(obs["pad"]) or abs(obs["angle"]) > 1.:
        raise RuntimeError(f"复位时柜体接触或旋钮未归零：{obs}")
    return obs


def reference_actions(w,start):
    near = w.kin.inverse(w.point,w.rotation,w.pre)
    arc = [near]
    angles = np.linspace(0., w.target_deg, 30)
    for angle in angles[1:]:
        rot = Rotation.from_rotvec(w.axis * math.radians(angle)).as_matrix() @ w.rotation
        arc.append(w.kin.inverse(w.point,rot,arc[-1]))
    arc = np.asarray(arc)
    if np.max(np.abs(np.diff(arc,axis=0))) > .3:
        raise RuntimeError("转动轨迹的 IK 分支不连续")
    retreat = w.kin.inverse(w.point+.065*w.axis,rot,arc[-1])
    closed = max(0.,w.grip_size[1]-.002)
    for phase,count,a,b,wa,wb in (
        ("接近",45,start,near,OPEN,OPEN), ("夹持",35,near,near,OPEN,closed),
        ("拧转",110,near,arc[-1],closed,closed), ("稳档",20,arc[-1],arc[-1],closed,closed),
        ("松开",24,arc[-1],arc[-1],closed,OPEN), ("退出",45,arc[-1],retreat,OPEN,OPEN),
        ("持档复核",18,retreat,retreat,OPEN,OPEN),
    ):
        for t in range(1,count+1):
            u = ease(t/count)
            if phase=="拧转":
                position = u*(len(arc)-1)
                k = min(int(position),len(arc)-2)
                q = arc[k]+(arc[k+1]-arc[k])*(position-k)
            else:
                q = a+(b-a)*u
            yield phase, np.r_[q,wa+(wb-wa)*u]


def execute(w, spec, policy, stopped, observer):
    import torch
    from isaaclab_arena.progress_tracking.completion_criteria import CompletionCriteria
    from isaaclab_arena.progress_tracking.progress_tracker import ProgressTracker
    from isaaclab_arena.tasks.predicates.temporal import TrueForConsecutiveStepsCfg
    flags = SimpleNamespace(grasp=False,turn=False,released=False)
    sequence = [grasp,turn,TrueForConsecutiveStepsCfg(predicate=released,required_steps=12)]
    tracker = ProgressTracker([CompletionCriteria("d3_turn_and_release",predicate_sequence=sequence)],1,"cpu")
    obs = reset(w, spec["seed"])
    start = obs["q"].copy()
    external = not isinstance(policy,str)
    actions = reference_actions(w,start) if policy=="reference" else None
    limits = w.kin.limits
    peak_pads = np.zeros(2)
    consecutive_grip = 0
    grasped = False
    loaded_turn = 0.
    peak_angle = obs["angle"]
    hold_steps = 0
    step = 0
    events = []
    latency, closed_loop_ms = [], []
    interventions = 0
    previous_assist = False
    lamp_initial, lamp_final = w.lamp(), None
    if lamp_initial:
        raise RuntimeError("复位后 018 储能指示仍点亮")
    images = observer.begin(obs)
    def policy_obs():
        item = {"agent_pos":np.r_[obs["q"],obs["width"]].astype(np.float32)}
        if images:
            item["pixels"] = images
        return item
    if external:
        policy.reset(policy_obs(),spec["instruction"],spec["policy_seed"])
    reason = "timeout"
    observed_at = time.perf_counter_ns()
    last_phase = None
    for step in range(1,spec["horizon"]+1):
        if stopped():
            reason = "interrupted"
            break
        begin = time.perf_counter_ns()
        assisted = False
        if external:
            action, assisted = policy.act(policy_obs(),spec["instruction"])
            phase = "策略执行"
        elif actions is None:
            action, phase = np.r_[start,OPEN], "静止对照"
        else:
            item = next(actions, None)
            if item is None:
                reason = "goal_not_held"
                break
            phase,action = item
        latency.append((time.perf_counter_ns()-begin)/1e6)
        try:
            action = np.asarray(action,dtype=float)
        except (ValueError,TypeError,OverflowError):
            reason = "invalid_action"
            break
        if (action.shape!=(7,) or not np.isfinite(action).all() or
                np.any(action[:6]<limits[:,0]) or np.any(action[:6]>limits[:,1]) or
                not 0. <= action[6] <= w.model["opening_max_m"]):
            reason = "invalid_action"
            break
        interventions += int(assisted and not previous_assist)
        previous_assist = assisted
        if phase != last_phase:
            observer.phase(phase)
            events.append(dict(phase=phase,step=step,angle_deg=obs["angle"]))
            last_phase = phase
        w.command(action[:6],action[6])
        observer.action(action[:6],action[6])
        cycle_pad = np.zeros(2)
        for sub in range(PHYSICS_HZ//30):
            obs = w.step()
            if sub==0:
                closed_loop_ms.append((w.effect_ns-observed_at)/1e6)
            observer.state(obs)
            peak_pads = np.maximum(peak_pads,obs["pad"])
            cycle_pad = np.maximum(cycle_pad,obs["pad"])
            peak_angle = max(peak_angle,obs["angle"])
            consecutive_grip = consecutive_grip+1 if min(obs["pad"])>0 else 0
            if consecutive_grip>=3 and not grasped:
                grasped = True
                events.append(dict(phase="双指承载",step=step,angle_deg=obs["angle"]))
            if grasped and consecutive_grip>0:
                loaded_turn = max(loaded_turn,obs["angle"])
            if obs["forbidden"]:
                reason = "non_target_contact"
                break
        observed_at = time.perf_counter_ns()
        images = observer.frame(phase,obs)
        if reason=="non_target_contact":
            break
        settled = (grasped and loaded_turn>=.45*w.target_deg and abs(obs["angle"]-w.target_deg)<=ANGLE_TOLERANCE
                   and obs["clearance_m"]>=.025 and obs["width"]>=.03 and not np.any(cycle_pad))
        hold_steps = hold_steps+1 if settled else 0
        flags.grasp,flags.turn,flags.released = grasped,loaded_turn>=.45*w.target_deg,settled
        tracker.step(flags,torch.tensor([step]))
        if tracker.is_complete().item():
            lamp_final = w.lamp()
            reason = "success" if lamp_final else "indicator_mismatch"
            break
    if lamp_final is None:
        lamp_final = w.lamp()
    return dict(reason=reason,success=reason=="success",steps=step,events=events,
                target_deg=w.target_deg,final_angle_deg=obs["angle"],peak_angle_deg=peak_angle,
                bilateral_turn_deg=loaded_turn,pad_impulses_Ns=peak_pads.tolist(),forbidden_contacts=obs["forbidden"],
                release_hold_steps=hold_steps,clearance_mm=1000*obs["clearance_m"],final_width_m=obs["width"],
                lamp_initial=lamp_initial,lamp_final=lamp_final,initial_q_rad=start.tolist(),
                interventions=interventions,disturbance_observed=False,policy_ms=latency,observation_to_physics_ms=closed_loop_ms)

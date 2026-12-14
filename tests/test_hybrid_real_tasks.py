"""Task-level integration tests that simulate robot workflows with FakeDaemon
and verify command-stream semantics beyond schema field matching.

Tasks:
  1. contact_search        Gradual force increase and F/T contact detection
  2. polishing_circle      Circular motion with constant normal force
  3. screwdriving          Simultaneous Fz pressure and Tz torque
  4. spiral_insertion      Spiral motion with Fz pressure for peg-in-hole search
  5. sine_force_sweep      Sinusoidal force commands for a tracking scenario
  6. multi_phase           Approach → contact → hold → release
  7. selection_switch      Switch S during execution (n_af 0→1)
  8. surface_follow        Tangential motion with constant normal force
"""
from __future__ import annotations

import math
import time

import numpy as np
import pytest

from fr3_stack.wire import SCHEMA


# ============================================================================
# 1. Contact search: gradual force increase and F/T contact detection
# ============================================================================

def test_task_contact_search(client_streaming, daemon_streaming):
    """Simulate pushing downward until wrench_ft detects contact (|Fz|>2 N).

    On each tick, the user loop:
      - Checks the latest state.wrench_ft.
      - Continues pushing if there is no contact.
      - Exits and resets the target force to zero on contact.
    """
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    # Simulate contact after t > 0.04: Fz becomes -3 N (the reaction force).
    def ft_fn(t):
        return (0, 0, -3.0, 0, 0, 0) if t > 0.04 else (0,) * 6

    contacted = False
    # Set S and the thresholds on the first tick.
    client_streaming.send_hybrid_force_position(
        target_pos=p0, target_quat_xyzw=q0,
        target_force=[0, 0, 0, 0, 0, 0],
        S=[1, 1, 0, 1, 1, 1],
        force_thresholds=[30.0] * 6,
        require_ft_sensor=False,
    )
    t0 = time.monotonic()
    target_fz = 0.0
    # Publish manually in the user loop. A background publish_loop would
    # repeatedly overwrite the injected contact signal with zero wrench.
    while time.monotonic() - t0 < 0.20:
        t = time.monotonic() - t0
        daemon_streaming.publish_state(
            pos=p0, quat_xyzw=q0, wrench_ft=ft_fn(t),
        )
        time.sleep(0.005)
        cur_fz = client_streaming.state.wrench_ft[2] \
            if client_streaming.state.has_ft_sensor else 0.0
        if abs(cur_fz) > 2.0:
            contacted = True
            target_fz = 0.0
            break
        target_fz = max(-5.0, target_fz - 0.5)
        client_streaming.send_hybrid_force_position(
            target_pos=p0, target_quat_xyzw=q0,
            target_force=[0, 0, target_fz, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )

    assert contacted, "Contact detection should trigger when |Fz|>2 N"
    payloads = daemon_streaming.drain_commands()
    assert len(payloads) >= 2
    # Fz decreases monotonically (increasing push magnitude) until contact.
    fzs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            fzs.append(list(cmd.config.hybrid.targetWrenchTr)[0])
    # At least one tick commands a nonzero push.
    assert any(f < -0.5 for f in fzs), f"Expected a pushing-force command, got {fzs}"


# ============================================================================
# 2. Surface polishing: circular motion with constant normal force
# ============================================================================

def test_task_polishing_circle(client_streaming, daemon_streaming):
    """Trace a 1 cm radius circle with a constant -5 N Z force for 60 ms."""
    p0 = np.array([0.4, 0.0, 0.5])
    q0 = (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    R = 0.01
    omega = 2 * math.pi  # 1 Hz

    def pose_fn(t):
        return (p0 + np.array([R * math.cos(omega * t),
                               R * math.sin(omega * t), 0])).tolist(), q0

    with daemon_streaming.publish_loop(
        pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.08, dt=0.01,
            target_fn=pose_fn,
            target_force=[0, 0, -5, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )

    payloads = daemon_streaming.drain_commands()
    xs, ys, fzs = [], [], []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            h = cmd.config.hybrid
            xs.append(list(h.targetPos)[0])
            ys.append(list(h.targetPos)[1])
            fzs.append(list(h.targetWrenchTr)[0])

    # The normal force remains -5 N.
    assert all(abs(f - (-5.0)) < 1e-9 for f in fzs), f"Fz is not constant: {fzs}"
    # The path stays near p0, within radius R plus tolerance.
    for x, y in zip(xs, ys):
        r = math.hypot(x - p0[0], y - p0[1])
        assert r <= R + 1e-9, f"Trajectory exceeds the radius: r={r}"
    # The trajectory reaches a substantial fraction of the circle radius.
    rs = [math.hypot(x - p0[0], y - p0[1]) for x, y in zip(xs, ys)]
    assert max(rs) > 0.5 * R, f"Circular trajectory did not expand: max r={max(rs):.4f}"


# ============================================================================
# 3. Screwdriving: simultaneous Fz pressure and Tz torque
# ============================================================================

def test_task_screwdriving(client_streaming, daemon_streaming):
    """S=[1,1,0,1,1,0] applies -3 N Fz and 0.5 N·m Tz for 60 ms."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.06, dt=0.02,
            target_force=[0, 0, -3, 0, 0, 0.5],
            S=[1, 1, 0, 1, 1, 0],
            require_ft_sensor=False,
        )

    payloads = daemon_streaming.drain_commands()
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            h = cmd.config.hybrid
            assert h.nAf == 2     # Fz + Tz
            twr = list(h.targetWrenchTr)
            # Tr row 0 = e_2 (Fz); row 1 = e_5 (Tz).
            assert twr[0] == pytest.approx(-3.0), f"Fz mismatch: {twr}"
            assert twr[1] == pytest.approx(0.5),  f"Tz mismatch: {twr}"


# ============================================================================
# 4. Spiral insertion: spiral motion with Fz pressure
# ============================================================================

def test_task_spiral_insertion(client_streaming, daemon_streaming):
    """Search for a peg hole with an xy spiral and continuous downward motion."""
    p0 = np.array([0.4, 0.0, 0.5])
    q0 = (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    def spiral(t):
        r = 0.001 + 0.005 * t            # Linearly increasing radius.
        theta = 4 * math.pi * t          # Rotation at 2 Hz.
        return (p0 + np.array([
            r * math.cos(theta),
            r * math.sin(theta),
            -0.001 * t,                 # Descend at 1 mm/s.
        ])).tolist(), q0

    with daemon_streaming.publish_loop(
        pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.08, dt=0.01,
            target_fn=spiral,
            target_force=[0, 0, -2, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )

    payloads = daemon_streaming.drain_commands()
    zs, rs = [], []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            pos = list(cmd.config.hybrid.targetPos)
            zs.append(pos[2])
            rs.append(math.hypot(pos[0] - p0[0], pos[1] - p0[1]))

    # z decreases monotonically, allowing small scheduling jitter.
    for a, b in zip(zs, zs[1:]):
        assert b <= a + 1e-9, f"z should not increase: {a} → {b}"
    # The radius increases monotonically.
    for a, b in zip(rs, rs[1:]):
        assert b >= a - 1e-9, f"Radius should not decrease: {a} → {b}"
    # The final radius is substantially larger than the initial radius.
    assert rs[-1] > rs[0] + 1e-4


# ============================================================================
# 5. Sinusoidal force commands: a force-tracking scenario
# ============================================================================

def test_task_sine_force_sweep(client_streaming, daemon_streaming):
    """Send Fz = 3·sin(2π·10·t) for 0.2 s and check the amplitude and peaks."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    # 10 Hz × 0.20 s spans two full cycles and reaches both peaks.
    AMP, FREQ, DUR, DT = 3.0, 10.0, 0.20, 0.005

    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        # Set S on the first tick.
        client_streaming.send_hybrid_force_position(
            target_pos=p0, target_quat_xyzw=q0,
            target_force=[0] * 6,
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )
        t0 = time.monotonic()
        next_t = t0
        while time.monotonic() - t0 < DUR:
            t = time.monotonic() - t0
            fz = AMP * math.sin(2 * math.pi * FREQ * t)
            client_streaming.send_hybrid_force_position(
                target_pos=p0, target_quat_xyzw=q0,
                target_force=[0, 0, fz, 0, 0, 0],
                S=[1, 1, 0, 1, 1, 1],
                require_ft_sensor=False,
            )
            next_t += DT
            sleep = next_t - time.monotonic()
            if sleep > 0:
                time.sleep(sleep)

    payloads = daemon_streaming.drain_commands()
    fzs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            fzs.append(list(cmd.config.hybrid.targetWrenchTr)[0])
    fzs = fzs[1:]   # The first tick commands zero.

    # Amplitudes stay in [-AMP, AMP], allowing small numerical errors.
    assert max(fzs) <= AMP + 1e-9
    assert min(fzs) >= -AMP - 1e-9
    # The command stream reaches values near both peaks.
    assert max(fzs) > 0.6 * AMP, f"Positive force peak not reached: max={max(fzs):.2f}"
    assert min(fzs) < -0.6 * AMP, f"Negative force peak not reached: min={min(fzs):.2f}"


# ============================================================================
# 6. Multi-phase task: approach → contact → hold → release
# ============================================================================

def test_task_multi_phase_approach_hold_retreat(
    client_streaming, daemon_streaming
):
    """Chain three phases through the APIs:
       phase A: ramp to 5 N with apply_effector_forces_along_axis
       phase B: hold with run_hybrid_force_position
       phase C: explicitly command zero force to release
    """
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        # Phase A: ramp up.
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.05, acc_duration=0.01, max_translation=0.05,
            forces=[0, 0, -5], dt=0.01, require_ft_sensor=False,
        )
        # Snapshot the command count to separate phases.
        mark_a = len(daemon_streaming.drain_commands())

        # Phase B: hold
        client_streaming.run_hybrid_force_position(
            duration=0.04, dt=0.02,
            target_force=[0, 0, -5, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )
        mark_b = len(daemon_streaming.drain_commands())

        # Phase C: release with a single zero-force command.
        client_streaming.send_hybrid_force_position(
            target_pos=p0, target_quat_xyzw=q0,
            target_force=[0] * 6,
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )
        mark_c = len(daemon_streaming.drain_commands())

    # Every phase sends at least one command.
    assert mark_a >= 2, f"Too few commands in phase A: {mark_a}"
    assert mark_b >= 1, f"Too few commands in phase B: {mark_b}"
    assert mark_c >= 1, f"Phase C sent no commands"


# ============================================================================
# 7. Switch S during execution: n_af 0 → 1
# ============================================================================

def test_task_selection_switch_mid_stream(
    client_streaming, daemon_streaming
):
    """Switch from S=[1]*6 (position control, n_af=0) to S=[1,1,0,1,1,1]
    (Fz force control, n_af=1) and verify the n_af transition."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        # Phase A: position control on all axes.
        for _ in range(3):
            client_streaming.send_hybrid_force_position(
                target_pos=p0, target_quat_xyzw=q0,
                target_force=[0] * 6,
                S=[1, 1, 1, 1, 1, 1],
                require_ft_sensor=False,
            )
        # Phase B: switch to Fz force control.
        for _ in range(3):
            client_streaming.send_hybrid_force_position(
                target_pos=p0, target_quat_xyzw=q0,
                target_force=[0, 0, -3, 0, 0, 0],
                S=[1, 1, 0, 1, 1, 1],
                require_ft_sensor=False,
            )

    payloads = daemon_streaming.drain_commands()
    n_afs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            n_afs.append(cmd.config.hybrid.nAf)

    # Observe the transition from 0 to 1.
    assert 0 in n_afs and 1 in n_afs, f"No n_af transition observed: {n_afs}"
    # All n_af=0 ticks precede the n_af=1 ticks.
    last_zero  = max(i for i, n in enumerate(n_afs) if n == 0)
    first_one  = min(i for i, n in enumerate(n_afs) if n == 1)
    assert last_zero < first_one, \
        f"Incorrect transition order: n_afs={n_afs} last_zero={last_zero} first_one={first_one}"


# ============================================================================
# 8. Surface following: tangential motion with constant normal force
# ============================================================================

def test_task_surface_following(client_streaming, daemon_streaming):
    """Move 1 cm along +X while applying a -4 N normal force along Z."""
    p0 = np.array([0.4, 0.0, 0.5])
    q0 = (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    DUR = 0.05

    def trajectory(t):
        return (p0 + np.array([0.01 * t / DUR, 0, 0])).tolist(), q0

    with daemon_streaming.publish_loop(
        pos=p0.tolist(), quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=DUR, dt=0.01,
            target_fn=trajectory,
            target_force=[0, 0, -4, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )

    payloads = daemon_streaming.drain_commands()
    xs, fzs = [], []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            xs.append(list(cmd.config.hybrid.targetPos)[0])
            fzs.append(list(cmd.config.hybrid.targetWrenchTr)[0])

    # x increases monotonically during tangential motion.
    for a, b in zip(xs, xs[1:]):
        assert b >= a - 1e-9, f"Tangential motion should be monotonic: {a} → {b}"
    # Final x approaches p0+0.01, allowing for the dt boundary.
    assert xs[-1] >= p0[0] + 0.005
    # Fz remains -4 N throughout.
    assert all(abs(f - (-4.0)) < 1e-9 for f in fzs), f"Normal force is not constant: {fzs}"

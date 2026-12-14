"""Additional tests for three hybrid APIs: boundary cases, argument validation,
keyword propagation, translation/rotation symmetry, Tr orthogonality, and ramp extremes.

Complements the 25 tests in tests/test_hybrid_force_position.py.

API groups:
  * send_hybrid_force_position       — one-shot commands
  * run_hybrid_force_position        — blocking streaming
  * apply_effector_forces_along_axis — force ramps along one axis
"""
from __future__ import annotations

import time

import numpy as np
import pytest

from fr3_stack.wire import SCHEMA


# ============================================================================
# send_hybrid_force_position — additional coverage
# ============================================================================

# --- Argument length validation --------------------------------------------

@pytest.mark.parametrize("target_pos", [
    [0.5, 0.0],            # Too short
    [0.5, 0.0, 0.4, 0.1],  # Too long
])
def test_send_hfp_rejects_bad_target_pos_length(client, daemon, target_pos):
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    with pytest.raises(ValueError):
        client.send_hybrid_force_position(
            target_pos=target_pos,
            target_quat_xyzw=[0, 0, 0, 1],
            target_force=[0.0] * 6,
        )


@pytest.mark.parametrize("quat", [
    [0, 0, 1],           # Too short
    [0, 0, 0, 1, 0],     # Too long
])
def test_send_hfp_rejects_bad_quat_length(client, daemon, quat):
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    with pytest.raises(ValueError):
        client.send_hybrid_force_position(
            target_pos=[0.5, 0.0, 0.4],
            target_quat_xyzw=quat,
            target_force=[0.0] * 6,
        )


@pytest.mark.parametrize("S", [
    [1, 1, 1, 1, 1],        # 5 dimensions
    [1, 1, 1, 1, 1, 1, 1],  # 7 dimensions
])
def test_send_hfp_rejects_bad_S_length(client, daemon, S):
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    with pytest.raises(ValueError, match="length 6"):
        client.send_hybrid_force_position(
            target_pos=[0.5, 0.0, 0.4],
            target_quat_xyzw=[0, 0, 0, 1],
            target_force=[0.0] * 6,
            S=S,
        )


@pytest.mark.parametrize("force", [
    [0.0] * 5,
    [0.0] * 7,
])
def test_send_hfp_rejects_bad_target_force_length(client, daemon, force):
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    with pytest.raises(ValueError, match="length 6"):
        client.send_hybrid_force_position(
            target_pos=[0.5, 0.0, 0.4],
            target_quat_xyzw=[0, 0, 0, 1],
            target_force=force,
        )


# --- S semantics -----------------------------------------------------------

def test_send_hfp_pure_force_mode_all_zeros(client, daemon):
    """S=[0]*6 enables force control on all six axes, with n_af=6."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[1, 2, 3, 0.1, 0.2, 0.3],
        S=[0, 0, 0, 0, 0, 0],
    )
    with daemon.recv_command() as cmd:
        h = cmd.config.hybrid
        assert h.nAf == 6
        # Tr is the identity: all force axes retain their original order.
        tr = np.array(list(h.tr)).reshape(6, 6)
        assert np.allclose(tr, np.eye(6))
        # All six force axes are active.
        assert list(h.targetWrenchTr) == pytest.approx([1, 2, 3, 0.1, 0.2, 0.3])


def test_send_hfp_pure_position_default(client, daemon):
    """The default S selects position control on all axes, with n_af=0."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[10, 20, 30, 0, 0, 0],   # All forces are ignored.
    )
    with daemon.recv_command() as cmd:
        h = cmd.config.hybrid
        assert h.nAf == 0
        # Wrenches in Tr space are zero on position-controlled axes.
        assert list(h.targetWrenchTr) == pytest.approx([0.0] * 6)


def test_send_hfp_torque_only_axis(client, daemon):
    """S=[1,1,1,1,1,0] selects torque control about Tz, with n_af=1."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[0, 0, 0, 0, 0, 0.5],
        S=[1, 1, 1, 1, 1, 0],
    )
    with daemon.recv_command() as cmd:
        h = cmd.config.hybrid
        assert h.nAf == 1
        # The first row of Tr is e_5 (the Tz axis, index 5).
        tr_row0 = list(h.tr)[:6]
        assert tr_row0 == pytest.approx([0, 0, 0, 0, 0, 1])
        assert list(h.targetWrenchTr)[0] == pytest.approx(0.5)


def test_send_hfp_force_and_torque_combined(client, daemon):
    """Screwdriving: S=[1,1,0,1,1,0] selects Fz and Tz, with n_af=2."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[0, 0, -5, 0, 0, 0.8],
        S=[1, 1, 0, 1, 1, 0],
    )
    with daemon.recv_command() as cmd:
        h = cmd.config.hybrid
        assert h.nAf == 2
        # The first two rows are e_2 (Fz) and e_5 (Tz), in S zero-entry order.
        tr = np.array(list(h.tr)).reshape(6, 6)
        assert tr[0].tolist() == pytest.approx([0, 0, 1, 0, 0, 0])
        assert tr[1].tolist() == pytest.approx([0, 0, 0, 0, 0, 1])
        # The first two wrench entries are (-5, 0.8).
        twr = list(h.targetWrenchTr)
        assert twr[0] == pytest.approx(-5.0)
        assert twr[1] == pytest.approx(0.8)


def test_send_hfp_target_force_on_pos_axes_ignored(client, daemon):
    """Silently ignore target_force on position-controlled axes."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[99, 99, -5, 99, 99, 99],   # Only Fz is active.
        S=[1, 1, 0, 1, 1, 1],
    )
    with daemon.recv_command() as cmd:
        h = cmd.config.hybrid
        twr = list(h.targetWrenchTr)
        assert twr[0] == pytest.approx(-5.0)
        # All remaining entries are zero.
        assert all(abs(x) < 1e-9 for x in twr[1:])


# --- Tr orthogonality and determinant --------------------------------------

@pytest.mark.parametrize("S", [
    [1, 1, 0, 1, 1, 1],      # 1 force axis
    [1, 1, 0, 1, 1, 0],      # 2 force axes
    [0, 0, 0, 1, 1, 1],      # 3 force axes
    [0, 0, 0, 0, 0, 0],      # 6 force axes
    [1, 1, 1, 1, 1, 1],      # 0 force axes
])
def test_send_hfp_tr_is_permutation_matrix(client, daemon, S):
    """Tr is a permutation matrix: one 1 per row/column, zeros elsewhere, det=±1."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[0.0] * 6,
        S=S,
    )
    with daemon.recv_command() as cmd:
        tr = np.array(list(cmd.config.hybrid.tr)).reshape(6, 6)
    # Exactly one 1 per row.
    assert np.allclose(tr.sum(axis=1), 1.0)
    # Exactly one 1 per column.
    assert np.allclose(tr.sum(axis=0), 1.0)
    # Only 0 and 1 are present.
    assert set(tr.flatten().tolist()).issubset({0.0, 1.0})
    # |det| = 1
    assert abs(abs(np.linalg.det(tr)) - 1.0) < 1e-9


# --- Keyword argument propagation ------------------------------------------

def test_send_hfp_position_kps_cart_length_check(client, daemon):
    """Reject position_kps_cart unless its length is six."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    with pytest.raises(ValueError):
        client.send_hybrid_force_position(
            target_pos=[0.5, 0.0, 0.4],
            target_quat_xyzw=[0, 0, 0, 1],
            target_force=[0.0] * 6,
            position_kps_cart=[100, 100, 100],   # Too short
        )


def test_send_hfp_require_ft_false_bypasses_gate(client, daemon):
    """Allow missing daemon wrench data when require_ft_sensor=False."""
    daemon.publish_until_received(client)   # No wrench_ft by default.
    client.send_hybrid_force_position(
        target_pos=[0.5, 0.0, 0.4],
        target_quat_xyzw=[0, 0, 0, 1],
        target_force=[0.0] * 6,
        require_ft_sensor=False,
    )
    with daemon.recv_command() as cmd:
        assert cmd.config.which() == "hybrid"


def test_send_hfp_blend_S_warns_once(client, daemon, caplog):
    """Warn once for S values in (0, 1), since HFVC is binary."""
    daemon.publish_until_received(client, wrench_ft=(0,) * 6)
    # Reset the module-level warning flag to isolate tests.
    import fr3_stack.wire as wire
    wire._S_BLEND_WARN_LOGGED = False
    import logging
    with caplog.at_level(logging.WARNING, logger="fr3_stack.wire"):
        client.send_hybrid_force_position(
            target_pos=[0.5, 0.0, 0.4],
            target_quat_xyzw=[0, 0, 0, 1],
            target_force=[0.0] * 6,
            S=[1.0, 1.0, 0.3, 1.0, 1.0, 1.0],   # 0.3 triggers the warning.
        )
    assert any("HFVC is binary" in r.message for r in caplog.records)


# ============================================================================
# run_hybrid_force_position — additional coverage
# ============================================================================

def test_run_hfp_target_poses_sequence_consumed(
    client_streaming, daemon_streaming
):
    """Advance the target_poses sequence by one entry per tick."""
    p_seed = (0.4, 0.0, 0.5)
    q0 = [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p_seed, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    poses = [
        ([0.40, 0.0, 0.5], q0),
        ([0.41, 0.0, 0.5], q0),
        ([0.42, 0.0, 0.5], q0),
        ([0.43, 0.0, 0.5], q0),
    ]
    with daemon_streaming.publish_loop(
        pos=p_seed, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.06, dt=0.02,
            target_poses=poses,
            require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    xs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            xs.append(list(cmd.config.hybrid.targetPos)[0])
    # Initial x targets increase and come from poses[].
    assert xs[0] == pytest.approx(0.40)
    # Subsequent x targets stay in [0.40, 0.43] and are monotonic.
    for a, b in zip(xs, xs[1:]):
        assert b >= a - 1e-9


def test_run_hfp_target_poses_with_extra_entries_allowed(
    client_streaming, daemon_streaming
):
    """Allow extra entries beyond duration/dt and ignore the unused ones."""
    p0 = (0.4, 0.0, 0.5)
    q0 = [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    # Supply ten entries when ceil(0.04/0.02)=2 are needed.
    poses = [([0.4 + 0.01*i, 0.0, 0.5], q0) for i in range(10)]
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.04, dt=0.02,
            target_poses=poses,
            require_ft_sensor=False,
        )   # Must not raise.


def test_run_hfp_S_propagates_each_tick(client_streaming, daemon_streaming):
    """Propagate the same S on every streaming tick."""
    p0, q0 = (0.4, 0.0, 0.5), [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.06, dt=0.02,
            target_force=[0, 0, -3, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    n_afs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            n_afs.append(cmd.config.hybrid.nAf)
    # Every tick has n_af=1.
    assert all(n == 1 for n in n_afs), n_afs


def test_run_hfp_thresholds_cached_after_first_tick(
    client_streaming, daemon_streaming
):
    """Set force_thresholds on the first tick and use the cache afterward."""
    p0, q0 = (0.4, 0.0, 0.5), [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    THRESH = [25.0] * 6
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.06, dt=0.02,
            target_force=[0, 0, -3, 0, 0, 0],
            S=[1, 1, 0, 1, 1, 1],
            force_thresholds=THRESH,
            require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    # The cache propagates the same thresholds on every tick.
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            assert list(cmd.config.hybrid.forceThresholds) == pytest.approx(THRESH)


def test_run_hfp_pure_force_S_all_zero(client_streaming, daemon_streaming):
    """With S=[0]*6, every tick has n_af=6 end to end."""
    p0, q0 = (0.4, 0.0, 0.5), [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.run_hybrid_force_position(
            duration=0.04, dt=0.02,
            target_force=[0, 0, -2, 0, 0, 0],
            S=[0, 0, 0, 0, 0, 0],
            require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            assert cmd.config.hybrid.nAf == 6


def test_run_hfp_duration_actually_elapses(client_streaming, daemon_streaming):
    """Block for approximately duration, allowing scheduling jitter."""
    p0, q0 = (0.4, 0.0, 0.5), [0, 0, 0, 1]
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        t0 = time.monotonic()
        client_streaming.run_hybrid_force_position(
            duration=0.10, dt=0.02, require_ft_sensor=False,
        )
        elapsed = time.monotonic() - t0
    # Allow scheduling tolerance around the requested duration.
    assert 0.09 <= elapsed <= 0.30, f"elapsed={elapsed:.3f}s"


# ============================================================================
# apply_effector_forces_along_axis — additional coverage
# ============================================================================

def test_apply_effector_acc_zero_no_ramp(client_streaming, daemon_streaming):
    """acc_duration=0 skips the ramp and applies full force until the final zero."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    mag = 5.0
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.04, acc_duration=0.0, max_translation=0.05,
            forces=[0, 0, -mag], dt=0.01, require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    # Exclude trailing zero-force commands from the check.
    fzs = []
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            fzs.append(list(cmd.config.hybrid.targetWrenchTr)[0])
    while fzs and abs(fzs[-1]) < 1e-9:
        fzs.pop()
    # Apply the full magnitude throughout (scale 1.0, no ramp).
    assert len(fzs) >= 1
    for v in fzs:
        assert abs(v) == pytest.approx(mag), f"acc=0 should skip the ramp, got {fzs}"


def test_apply_effector_diagonal_force_orthonormal_tr(
    client_streaming, daemon_streaming
):
    """A force along [1,1,0]/√2 yields an orthonormal 3D block in Tr."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.04, acc_duration=0.01, max_translation=0.05,
            forces=[3.0, 3.0, 0.0], dt=0.01, require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    assert len(payloads) >= 1
    with SCHEMA.Command.from_bytes(payloads[0]) as cmd:
        tr = np.array(list(cmd.config.hybrid.tr)).reshape(6, 6)
        # The translation block has mutually orthogonal unit rows.
        T3 = tr[:3, :3]
        gram = T3 @ T3.T
        assert np.allclose(gram, np.eye(3), atol=1e-9), \
            f"Tr translation block is not orthonormal:\n{gram}"
        # The first unit row follows the normalized force direction.
        u = np.array([3.0, 3.0, 0.0]); u /= np.linalg.norm(u)
        assert np.allclose(T3[0], u, atol=1e-9)
        # The rotation block remains the identity (position control).
        T_rot = tr[3:, 3:]
        assert np.allclose(T_rot, np.eye(3))


def test_apply_effector_anchored_pose_during_run(
    client_streaming, daemon_streaming
):
    """Keep targetPos at p0 while position drifts below max_translation."""
    p0 = (0.4, 0.0, 0.5)
    q0 = (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )

    # Let the reported position drift without triggering max_translation.
    def pos_fn(t):
        return (p0[0] + 0.01 * t, p0[1], p0[2])

    with daemon_streaming.publish_loop(
        period=0.005, pos_fn=pos_fn, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.05, acc_duration=0.01, max_translation=0.10,
            forces=[0, 0, -3], dt=0.01, require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    assert len(payloads) >= 2
    # Every tick keeps targetPos at p0 rather than the current state.pos.
    for raw in payloads:
        with SCHEMA.Command.from_bytes(raw) as cmd:
            assert list(cmd.config.hybrid.targetPos) == pytest.approx(list(p0))


def test_apply_effector_require_ft_false_skips_gate(
    client_streaming, daemon_streaming
):
    """Allow missing wrench_ft when require_ft_sensor=False."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0,   # No wrench_ft.
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0,   # Still no wrench_ft.
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.04, acc_duration=0.01, max_translation=0.05,
            forces=[0, 0, -3], dt=0.01, require_ft_sensor=False,
        )   # Must not raise.


def test_apply_effector_position_kps_cart_propagates(
    client_streaming, daemon_streaming
):
    """Propagate position_kps_cart to cmd.k on the wire."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    K = [1234.0, 1234.0, 1234.0, 56.0, 56.0, 56.0]
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.04, acc_duration=0.01, max_translation=0.05,
            forces=[0, 0, -3], dt=0.01,
            position_kps_cart=K,
            require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    assert len(payloads) >= 1
    with SCHEMA.Command.from_bytes(payloads[0]) as cmd:
        assert list(cmd.config.hybrid.k) == pytest.approx(K)


@pytest.mark.parametrize("forces", [
    [0, 0, 1],
    [0, 0, -1],
    [1, 0, 0],
    [0, 1, 0],
    [1, 1, 1],
    [3, 4, 0],   # Magnitude 5; a known orthogonalization corner case.
])
def test_apply_effector_tr_first_row_aligned_with_forces(
    client_streaming, daemon_streaming, forces
):
    """The first three entries of Tr row 0 equal forces / ‖forces‖."""
    p0, q0 = (0.4, 0.0, 0.5), (0, 0, 0, 1)
    daemon_streaming.publish_until_received(
        client_streaming, pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    )
    with daemon_streaming.publish_loop(
        pos=p0, quat_xyzw=q0, wrench_ft=(0,) * 6,
    ):
        client_streaming.apply_effector_forces_along_axis(
            run_duration=0.04, acc_duration=0.01, max_translation=0.05,
            forces=forces, dt=0.01, require_ft_sensor=False,
        )
    payloads = daemon_streaming.drain_commands()
    f = np.asarray(forces, dtype=float); f /= np.linalg.norm(f)
    with SCHEMA.Command.from_bytes(payloads[0]) as cmd:
        tr_row0_trans = np.array(list(cmd.config.hybrid.tr)[:3])
        assert np.allclose(tr_row0_trans, f, atol=1e-9), \
            f"Tr first row differs from unit force: {tr_row0_trans} vs {f}"

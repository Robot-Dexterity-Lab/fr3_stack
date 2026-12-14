# Joint-space simulation parameter identification and hardware collection TODO

Updated: 2026-09-23. This document records pending work and acceptance criteria;
it does not claim that features are complete or validated on hardware.

Evaluation baseline: `feat/sysid-1khz-ring-log`, commit
`2c960fb526d3aca0ddad7c80275cfee4b5c1e08b`, associated with
[PR #5](https://github.com/Robot-Dexterity-Lab/fr3_stack/pull/5).

Implementation status: this repository includes writer error handling, CSV v2
joint logs, independent recording start/stop/status interfaces, and system
identification (SI) excitation scripts and tests, integrated into main through
PR #5. See [recording](docs/recording.md) and [joint collection](docs/joint-sysid.md).
The full daemon build, deployment, and hardware acceptance remain pending.

Goal: improve the existing fr3-stack logging to collect reproducible hardware
data, replay the same joint targets in an independent simulation, and fit
simulation parameters from closed-loop trajectory error. Evaluate training and
deployment only after independent validation. The chosen approach is simulation
parameter identification, rather than traditional inverse-dynamics regression.

The joint-space approach is established: a collection script or policy generates
joint-position targets, the robot uses joint impedance, and the independent
simulation replays the control contract recorded in the files. SimToolReal does
not depend on or import fr3-stack. The user confirmed the mounting order as
FR3 → adapter → XHand, with mounting geometry and frames matching simulation.
The installed mass, center of mass, and inertia still need confirmation. The asset
URDF gives a total XHand mass of approximately 1.101 kg, with no separate inertia
for the adapter. This model value cannot be used directly as the payload of the
complete physical end-effector assembly.

## Repository responsibilities and current status

| Repository / operator | Existing capabilities | Responsibilities and gaps in this workflow |
| --- | --- | --- |
| `fr3_stack` | Continuous joint interface, NUC 1 kHz impedance, excitation scripts, fixed writer, CSV v2 joint logs, and independent recording control | Full build, NUC acceptance, experiment metadata, and export remain pending; the joint interface does not need reimplementation |
| `simtoolreal-fr3-xhand` | `franka_xhand_calibrated` and the existing implicit-PD training path | Independently implement file validation, joint-controller replay, parameter fitting, validation, and profiles; this SI workflow is not yet implemented |
| On-site operators | User-confirmed mounting chain and matching geometry/frames | Confirm payload, hand posture, actual controller configuration, and workspace; accept each arm separately |

The simulation repository contains the full design in `docs/joint_space_sysid.md`
and its implementation checklist. This document
covers the hardware side and the acceptance order across repositories. The
simulation design defines the file contract; adapters must not introduce sibling
repository paths or runtime dependencies. Collection code, design, and pending
work are maintained together in this repository; end-to-end identification is
not complete.

## Completed evaluations

- [x] Confirmed that the feature branch has a 1 kHz SPSC ring buffer, a non-real-time
  CSV writer, and the daemon's `--log-1khz` option.
- [x] Built and tested the logging module independently: 45 checks passed.
- [x] Built controller math tests independently with a libfranka mock: 74 checks passed.
- [x] Reproduced false success on write failure: writing to `/dev/full` still reported
  `ok=1, written=1, dropped=0`.
- [x] Reproduced target-semantics mismatch: with a 10 mm input and EMA alpha=0.05,
  the first-cycle spring target was 0.5 mm while the logged target remained 10 mm.
- [x] Attempted CMake configuration: missing local libfranka blocked configuration;
  the full daemon build result remains unknown.
- [x] Validated the new joint-trajectory script in software: 40 trajectory/fault/
  FakeDaemon tests and 29 existing client tests passed. All four modes produced
  offline previews, and the strict documentation build passed.
- [x] Validated the logging fixes: 105 ring/writer assertions and 88 controller/
  same-tick capture assertions passed, along with writer AddressSanitizer and
  UndefinedBehaviorSanitizer checks. Coverage includes short writes, header/batch/
  final flush, close, `/dev/full`, 80-column CSV, and target changes/holds/resets/
  mode switches.
- [x] Validated independent recording in software: all 238 Python regression tests,
  including an actual C++ REQ/REP service, passed. Dynamic recording lifecycle
  checks passed 24 assertions and ASan/UBSan; ring/writer regression passed 105
  assertions. Coverage includes concurrent stop/drain, consecutive recordings,
  stale IDs, file protection, I/O errors, CLI, timeout recovery, and independence
  from the motion channel. Strict documentation build, launcher shell syntax,
  and Compose YAML field checks passed. Docker Compose CLI was unavailable locally;
  full Compose parsing and container execution await NUC acceptance.
- [x] Checked main integration: retained SI excitation scripts and tests and aligned
  logging implementation, usage documentation, and pending work. All 278 Python
  regression tests, 88 C++ controller assertions, and the strict documentation
  build passed.

These are software evaluation results, not evidence of accepted NUC real-time
performance, a complete build, or robot behavior. Maintain this document alongside
the collection source; passing software tests does not establish robot deployment.

## 1. Pre-merge fixes and interface definitions

- [x] Independent recording control: Python `start_recording` / `stop_recording` /
  `recording_status` and the `fr3-recording` CLI use acknowledged requests on a
  separate port 5557 REQ/REP channel without changing the motion control mode.
  Recording defaults to off; stop waits for draining and close before returning.
  Recording IDs prevent stale stop requests from ending a new experiment, and
  existing files cannot be overwritten. Compose adds a persistent `/recordings`
  mount, allowing consecutive files to be recorded by the same daemon.
- [ ] Update and build main on the NUC and install the matching workstation Python
  client. Verify port 5557 recording control, uninterrupted control/state streams,
  stop's `complete` flag and counts, persistent host files, and per-recording time/
  sequence resets. Older daemons do not support this interface; updating only the
  workstation does not enable it.

- [x] **P1: Fix false success on write failures (implemented; deployment pending).**
  Affects `src/ring_log_writer.cpp` and `include/fr3_stack/ring_log_writer.hpp`.
  Check `fwrite`, `fflush`, and `fclose`, preserve diagnostic errors, and invalidate
  failed logs. Distinguish enqueued, written, and successfully completed counts;
  never report a failed log as complete. Keep file handling and error reporting
  outside the real-time path so write failures neither block the RT callback nor
  abruptly alter control behavior.
  **Acceptance:** detect `/dev/full` and simulated short writes/flush failures while
  retaining passing normal-CSV, shutdown-drain, and repeated-stop tests. The first
  failed operation and errno are preserved; flushed/discarded/dropped counts are
  distinct. I/O is complete only after successful close with no dropped frames.
  Failure does not change control behavior; after all threads shut down normally,
  the daemon reports incomplete logging with exit code 2.

- [ ] **P2: Define the processing stage of recorded targets.**
  Affects `Controller::pose_target()`, Cartesian controllers, and `src/main.cpp`.
  Logging currently captures the dispatcher-processed `cfg_.target`, which may
  already be interpolated but is still before the controller EMA. Choose and
  document whether replay reproduces the EMA configuration and initial state from
  this target, or logging also captures the filtered target. Do not apply client
  interpolation again to already-interpolated per-cycle targets.
  **Acceptance:** for the same state/target sequence, replay matches the controller
  spring term cycle by cycle, covering EMA enabled/disabled, resets, streamed
  targets, and generator paths.

- [x] Added regression coverage for writer error paths and joint-target semantics;
  ran logging and controller math tests. Full Cartesian target replay semantics
  remain tracked under P2 above.
- [x] Added per-cycle joint targets for joint collection. CSV v2 records the target
  received by the controller and the filtered target actually used, together with
  K, D, `filter_alpha`, reset state, and compensation settings; it defines sampling
  order relative to torque computation.
  **Acceptance:** a known joint-target sequence reproduces per-cycle filtered
  targets and control outputs. Added `joint_target_valid`, a reset counter,
  `robot_time_s`, and `control_period_s`; the original 45 columns retain their
  positions and 35 columns are appended. Joint fields in other modes are explicitly
  invalid; zeros must not be interpreted as targets.
- [ ] Make joint-target logging and writer fixes prerequisites for the main workflow.
  Keep Cartesian target semantics as a separate item for those control modes;
  fixing Cartesian columns alone does not establish complete joint data.
- [ ] Define each tick's ordering of state acquisition, command selection, EMA,
  control computation, and final limiting. Current `t_s` is captured at the end of
  the callback and must not be labeled as the state sampling time; record actual
  periods and timing events. Initial filter state, the rate limiter's previous
  torque, resets/switches, and startup intervals must be reproducible.
  **Acceptance:** synthetic target changes and holds associate state, target, and
  output frame by frame without a one-frame offset. Local shared-capture and
  same-tick target tests passed; robot time and callback period were added. Full
  dispatcher/NUC acceptance, initial limiter state, and run metadata remain pending.
- [x] Updated the relevant guides, `HARDWARE_CHECKLIST.md`, and `CHANGELOG.md`,
  distinguishing passed checks from pending validation.
- [ ] Build the full daemon with matching libfranka and other dependencies and
  validate the CMake test targets.
  **Acceptance:** the complete build and `controller_math`, `ring_log`, and
  `recording` tests pass. Build `recording_test_server`, enable Python/C++ integration
  tests, and retain the build version and results.

## 2. Hardware collection entry points and data contract

- [x] Added the independent recording port and persistent output directory to the
  `fr3-stack` launcher and `containers/compose.yml`. Use `fr3-recording` to toggle
  recording; the existing `--log-1khz` flag belongs to the daemon and cannot be
  passed directly to `./fr3-stack up cart`.
- [ ] **NUC acceptance:** container logs reach an explicit host directory, status
  queries work, and restarting does not overwrite existing experiment data.

- [x] Added `examples/joint_sysid.py`: hold / sine / chirp / multisine, offline
  CSV/SVG previews, and an explicit `--execute` mode that sends through
  `Robot.send_joint_impedance`. It anchors to the current stationary joint pose
  without automatically homing and saves sent parameters, timing, state, and
  failure reasons. See [Joint excitation](docs/joint-sysid.md). Client recordings
  are explicitly labeled as non-1-kHz data.
- [ ] Select per-joint amplitudes and frequency bands on site and complete hardware
  acceptance. The script checks joint ranges and continuous-reference velocity,
  acceleration, and jerk. Collision/torque prediction is not implemented; the
  swept arm/hand workspace needs separate checking. Do not directly transplant
  Cartesian example parameters from other projects. Formal identification still depends
  on the logging fixes in section 1.

- [ ] Generate versioned JSON metadata for every collection and identify the
  experiment time interval being extracted. Save the code commit, robot/firmware
  versions, initial joint pose, actual gains, target hold/filter configuration,
  friction-compensation setting, torque limits, end-effector frame, tool payload,
  trajectory parameters, and abnormal termination reason. Read the effective
  configuration rather than only the default YAML; account for Python sticky caches.

- [ ] Implement log-integrity checks and file export for independent simulation.
  Align with the simulation design draft `joint_sysid_recording/v1`, freezing
  fields/types before implementation. Current CSV fields `q0..q6`, `ee_*`, and
  `tgt_*` differ from upstream; explicitly map joint names, indices, units, and
  xyzw quaternions. Preserve the distinction between measured and commanded
  torque and the timing semantics of sampling/command cycles. Retain and check
  `t_s` and `seq`; logs with missing frames are not uniformly sampled 1 kHz data.
  **Acceptance:** known numerical fixtures convert correctly. Reject or explicitly
  invalidate data with missing frames, write failures, controller switches, or
  abnormal termination.
- [ ] Preserve raw NUC data as read-only. Exports record source-file hashes,
  converter version, filtering/rejection reasons, writer completion state and
  counts, configuration provenance, hand posture, payload, and training/validation
  split. Client `fr3_joint_excitation/v1` files remain diagnostic data and cannot
  simply be renamed as complete 1 kHz recordings.
- [ ] Replay the timeline of targets actually applied on the NUC, retaining command
  associations where supported. PC transmission and NUC application use different
  clocks; clock offset, network time, and filter latency must not all be fitted
  as motor delay. Missing per-cycle targets cannot be filled with zeros or
  replaced with upstream Cartesian files.

## 3. NUC and hardware acceptance

This stage requires on-site operators. Refer to the feature branch's
[HARDWARE_CHECKLIST.md](https://github.com/Robot-Dexterity-Lab/fr3_stack/blob/2c960fb/HARDWARE_CHECKLIST.md).

- [ ] Record the actual robot model, Desk system version, NUC real-time kernel,
  and libfranka version; confirm compatibility.
- [ ] Confirm the installed end-effector assembly, tool frame, mass, center of
  mass, and inertia. Collection and simulation must use the same configuration.
  An installed XHand, Bota sensor, or quick changer cannot simply reuse the
  upstream Franka Hand model.
- [ ] Record physical payload measurements/estimates and their uncertainty
  separately from Desk/libfranka configuration values and their sources. Specify
  the center-of-mass frame, inertia reference point, and included components;
  `m_load=0` does not mean XHand is absent. Offline validation and replay can be
  developed while payload is unknown, but fits using nominal payloads are
  exploratory and cannot be accepted as actual physical parameters.
- [ ] Confirm that only one control stack owns the robot's FCI. Check the initial
  pose and approach path, workspace, and on-site stopping procedure. Record the
  actual error/collision/torque limits in the experiment configuration; do not
  arbitrarily relax them to finish excitation.
- [ ] First hold the current pose and record for approximately 60 seconds. Check
  record count, `seq` continuity, the distribution of `t_s` intervals, and zero
  dropped frames. Continuous sequence numbers only establish continuity among
  executed callbacks; also inspect actual timing and libfranka communication/
  control errors.
- [ ] Compare behavior and real-time performance with logging enabled and disabled
  under the same conditions. Record anomalies, latency, and logging throughput.
- [ ] Use small, low-frequency motions selected on site to check state, target,
  and torque columns and termination behavior before expanding excitation.
- [ ] Confirm successful CSV and metadata storage on the collection side before
  starting the next experiment.

**Acceptance for this stage:** the full build and logging work; holds and small
motions have no unexplained anomalies; logs are complete, target semantics are
explicit, and real-time performance meets thresholds recorded in advance.

## 4. Simulation alignment, identification, and independent validation

- [ ] Use a nominal 1 ms physics/control step in an independent simulation
  calibration environment and fix the XHand posture. Disable conflicting arm
  implicit drives during explicit effort control; handle hand holding separately.
  Initialize q/dq only at the start. Measured q at each step is a comparison
  reference, not a value to write into simulation to manufacture replay agreement.
- [ ] Reproduce the recorded joint-control contract in an independent IsaacLab
  replay environment: joint-target filtering, K/D, joint-limit effects, torque
  limits, and gravity/Coriolis compensation conventions. File exchange must not
  introduce a fr3-stack runtime dependency. For separate Cartesian experiments,
  also validate orientation error, nullspace behavior, and end-effector/Jacobian
  reference points; copying K and D alone does not establish controller equivalence.
- [ ] Compare control outputs on deterministic state/target sequences before
  comparing complete trajectories.
  **Acceptance:** identical inputs produce matching outputs within explicit
  numerical tolerances, with remaining differences documented.
- [ ] Document the current control law as
  `K*(EMA(q_ref)-q)-D*dq+Coriolis+joint_limit_terms+optional_friction_compensation`,
  rather than `D*(dq_ref-dq)`. Replay pre-EMA targets first and check post-EMA
  targets; disable duplicate filtering for diagnostic replay of post-EMA targets.
  Check gravity and downstream libfranka filtering/torque conventions separately;
  do not double-compensate or assume commanded torque equals actual total torque.
- [ ] Collect identification and independent validation sets using the joint
  trajectory plan below. Three repeats per group are recommended; record
  temperature/operating state and start each group from the same checked pose.
  Do not use the independent validation set to tune parameters or trajectories.
- [ ] Confirm and record `use_friction=false` in the first round. If compensation
  is enabled for later deployment, reproduce it in simulation and revalidate.
- [ ] Check the pinned IsaacLab/PhysX parameter APIs, units, and per-joint mapping
  before use. Read parameters back after writing them and run behavioral fixtures.
  Joint friction and contact friction are distinct; armature must not double-count
  link inertia.
- [ ] Start with a small parameter set constrained by the data, then evaluate
  static/dynamic/viscous friction, armature, and actuation delay incrementally.
  Record finite physical bounds and their rationale, fixed parameters, units,
  the delay insertion point, and time values in seconds. The upstream 29-dimensional
  parameterization is not required; fix weakly identifiable terms to nominal
  values with documented sources.
- [ ] Fix the objective: weight training runs equally and normalize q/dq errors
  using fixed scales derived from training data or task tolerances. Specify
  weights, scoring intervals, and warm-up; separately report raw per-joint errors
  in rad and rad/s. Do not tune normalization on validation data or let each
  candidate rescale its own errors. Save divergence reasons and apply explicit
  failure rules.
- [ ] Save the unidentified baseline first, validate with a small seeded CMA-ES
  search, and expand based on measured runtime. Save parameter bounds, seeds,
  data splits, code/asset hashes, optimizer state, per-recording losses, and
  best parameters.
- [ ] Check multiple seeds, repeated recordings, parameter sensitivity, boundary
  saturation, and parameter stability. Lower trajectory error establishes a
  better fit under those conditions, not unique true physical parameters.
- [ ] Compare end-effector position/orientation and per-joint position/velocity
  errors on independent validation data, including changed gains/poses. Set
  task-specific thresholds in advance; the upstream result of approximately
  3.6 mm is not a guarantee for this robot.
- [ ] Collect, fit, and validate each arm separately; do not assume shared
  friction parameters.
- [ ] Export versioned profiles with robot/joint names, parameters/units,
  controller contract, payload/hand posture, model/source versions, identification
  dt, delay semantics, data hashes, validation scope/results, and limitations.
  Replaying a profile in a fresh checkout must reproduce metrics within stated
  tolerances. Do not change USD assets or training configuration by default.

### Joint trajectory plan (structure selected; amplitudes and bands pending on-site selection)

| Stage | Trajectory | Purpose |
| --- | --- | --- |
| Logging acceptance | Stationary hold, then small low-frequency sines one joint at a time while holding the others | Check directions, target filtering, logging, and termination; this alone cannot identify all parameters |
| Identification A | Smooth chirps from J1 through J7, one joint at a time, covering both motion directions and multiple speeds | Observe frequency response, tracking, and friction effects; record other joints' responses too |
| Identification B | Multi-joint multisine with different phase/frequency combinations per joint, grouped first if necessary | Add simultaneous-motion and coupling information; check whether actual signals constrain the fitted parameters |
| Independent validation | Reserved multisine with new phases or a different sweep, plus smooth joint-waypoint trajectories within the task range | Check unseen trajectories and the actual motion distribution beyond fitting data |

- [ ] Design trajectories near several checked poses used in the actual task.
  Change pose, frequency band, or amplitude one at a time and retain each
  configuration. In the first round, fix XHand posture, hold no object, and stay
  in free space; validate contact and finger dynamics separately.
- [ ] Use smooth envelopes and bounded start/stop transitions instead of jumping
  directly to the first sine sample. For a single-frequency component, velocity
  and acceleration amplitudes grow as `2*pi*f*A` and `(2*pi*f)^2*A`. Check complete
  derivatives for multisine sums, chirps, and envelope segments, not only
  individual sine components.
- [ ] After payload confirmation and low-amplitude acceptance, select frequency
  bands incrementally using response signal-to-noise ratio, tracking error,
  torque, and torque rate. Reduce amplitude as frequency increases, but do not
  claim identification of a band where actual joints barely move. Keep gains
  and filtering fixed; assess transfer to changed gains in separate experiments.
- [ ] Retain bidirectional motion near zero velocity and assess identifiability
  of static/dynamic friction, inertia, and delay. A single low-frequency motion
  does not guarantee separation of every parameter; check repeated-fit stability,
  parameter bounds, and validation error.
- [ ] Fix validation splits before tuning and group by complete recording. Do not
  randomly split adjacent samples from one trajectory into training and validation.
  After initial per-joint checks, reserve at least one independent multi-joint
  validation group.
- [ ] Distinguish training, tuning-validation, and final test sets. A validation
  result used to change parameter bounds, models, or trajectories is no longer
  unseen data; reserve a separate final test. Set final error thresholds before
  testing based on task requirements and repeatability.

Design reference: [DLR research on closed-loop robot chirp and multisine excitation](https://elib.dlr.de/78270/).
The joint experiment sequence above is a recommendation for this project, not a
set of hardware parameters supplied by that paper.

## 5. Before policy deployment

- [ ] Pin validated model, tool-configuration, and control-parameter versions;
  keep observation/action conventions consistent between training and deployment.
- [ ] Evaluate transfer separately at the current training rates of 120 Hz physics
  and 60 Hz policy. A 3 ms delay at 1 kHz is neither three 120 Hz steps nor three
  policy steps; implement and validate the timing model before integration.
- [ ] The current simulation implicit PD and hardware explicit joint impedance
  have not been validated as equivalent. Validate an approximation or add an
  optional matching controller, preserve baseline comparisons, and enable changes
  only through an explicit profile. Retain 19 actions, 110 policy observations,
  132 critic observations, and task/training defaults; matching dimensions alone
  do not guarantee behavioral compatibility with existing checkpoints.
- [ ] Validate finger drives, contact materials, object dynamics, and changing hand
  postures separately; seven-joint arm SI does not cover them.
- [ ] If MuJoCo is part of deployment, define its role. IsaacLab/hardware alignment
  does not replace MuJoCo/hardware validation.
- [ ] Validate single-arm policies within the target task range before assessing
  dual-arm execution synchronization, shared frames, collisions, and fault handling.
  The existing dual-arm coordinator does not establish synchronized execution or
  hardware stop guarantees.

## 6. Delivery order and completion criteria

| Gate | Owner | Required evidence |
| --- | --- | --- |
| G0: Valid data | Hardware side + simulation validator | Writer fixes, complete per-cycle joint targets/states, actual configuration and payload provenance, and no unexplained timing/frame-loss issues |
| G1: Trustworthy replay | Simulation | Controller fixtures, correct drive/gravity/filter conventions, and a reproducible single-environment nominal baseline |
| G2: Working optimization | Simulation | Effective parameter readback and behavioral checks, small-scale search, failure handling, and checkpoint/profile reproducibility |
| G3: Valid profile | Simulation + independent hardware data | Unseen recordings improve on or meet predefined baseline thresholds, repeatability/identifiability report, export, and reproduction in a clean environment |
| G4: Training transfer | Simulation/deployment evaluation | Opt-in controlled comparisons with actual controllers and timesteps, with supported scope and unresolved errors stated |

Next concrete work: build and accept the fixed writer and joint logging on the
NUC, then add experiment metadata and file export. The simulation repository can
independently start with the schema, synthetic fixtures, and validator before
single-environment controller replay. Begin formal fitting only after G0 and G1
pass. Complete local documentation does not establish any hardware acceptance
or SI implementation milestone.

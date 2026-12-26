# Web route planner — plan

A website where team members plan an FLL run on the BIOGLOW mat, tweak it,
attach attachment-motor actions, and download a Python file that goes straight
onto the SPIKE Prime hub.

Work through it top to bottom. Each step lists what to do and how we know it is
done. Tick the box when a step is merged.

---

## Where we are starting from

Facts measured on the current code (September 2026), so later steps can be
checked against them.

**The motion math is already portable.**
Segments, kinematics, constraints, feedforward and `TrajectoryBuilder` are plain
Python with no numpy. Building the `fll_run_template.py` run takes **38 ms** and
exporting it **10 ms** in CPython. The 1.6 s start-up is pygame and image
loading, none of which the web planner needs.

**Today's pipeline has three manual steps on two machines.**

```
fll_run_template.py  ->  Trajectory/TXT/run_a.txt  ->  tools/txt_to_py.py  ->  traj_run_a.py  ->  runs.py (hand-written marker functions)
```

Only the last file reaches the hub. The steps can get out of sync, and already
have (see step 0.1).

**What ties the math to the desktop simulator:**

| Coupling | Where | Size of fix |
|---|---|---|
| `import pygame` used only in one type hint (`pygame_vector_to_point`) | `Components/BetterClasses/mathEx.py:3,434` | tiny |
| `import pygame` for `get_ticks()` | `Trajectory/Control/Controllers/PIDController.py` | tiny |
| `import matplotlib` used only by `graph_motion_states` | `Trajectory/Segments/Primitives/generic.py:4,188` | tiny |
| Loads ~70 menu images at import, calls `screeninfo`, raises `FONT NOT FOUND` | `Components/Constants/constants.py`, `screenSize.py` | medium |
| Builder reads kinematics and constraints from `sim.presets` | `Trajectory/trajectoryBuilder.py:15-42` | small |
| Generator calls `sim.robot.to_motor_power` and `sim.constants.kinematics` | `Trajectory/trajectoryGenerator.py:47-53` | small |
| Errors are `print()`ed, e.g. markers silently discarded | `trajectoryBuilder.py:333,557-580` | small |

**Robot and field facts the web UI must reproduce** (from `constants.py`):

- Field is 200.5 × 114.3 cm, origin at the centre.
- **+x is UP the screen, +y is RIGHT**; heading 0 faces up; angles increase
  counter-clockwise.
- Robot is 19 cm wide by 14 cm long, with a 16 cm track width and a
  -3.5 cm centre-of-rotation offset (+x forward). Max velocity is 64.3 cm/s at
  `MAX_POWER` 100.
- In `Robot/fll_robot_team.png`, the front of the robot points at the LEFT edge
  of the image.
- Hub attachment motors are `core.leftTask` (port A) and `core.rightTask`
  (port E). Both are Pybricks `Motor`s and either may be `None`. Since the
  rebuild (2026-09-27) the drive wheels are on F (left) and B (right), and
  there are no colour sensors; the quick-start's `config.py` is the record.

---

## Architecture decisions

Settled unless we find a reason to revisit them.

1. **One copy of the motion math, in Python.** The website runs the existing
   library in the browser with **Pyodide**. We do not port it to JavaScript: two
   copies drift, and the hub output must match the desktop tool exactly.
2. **Served from our own container, and still a static bundle.** A Docker image
   (Vite build → nginx) runs on the team's VPS, or on a machine at home put
   online through a Cloudflare tunnel. Having a server is a deployment
   convenience, not a reason to move the maths onto it: the page stays static
   and all the Python still runs in the browser, so the planner keeps working
   at a venue once it is loaded.
   Pyodide and the wheel are **vendored into the image** rather than pulled from
   a CDN, so nothing external is needed at run time and a locked-down school
   network cannot break it. Runs are saved in the browser and
   exported/imported as a `.json` file, unless we add shared storage in 2.8.
3. **Draw with a normal HTML canvas**, not pygame-in-the-browser. The pygame
   menus are image-based and we want a better UI, not a port of the old one.
4. **The run is a list of steps, and that list is the source of truth.** The
   field view and a read-only "Python view" are both generated from it. We do
   not try to sync edits in both directions between blocks and text.
5. **The website writes the whole hub file,** including the marker functions.
   Kids never hand-match a tuple of functions to marker order again.
6. **The web code lives in this repo under `web/`**, so the site and the Python
   package always come from the same commit.

---

## Phase 0 — housekeeping

- [x] **0.1 Refresh the stale hub file.** `traj_run_a.py` (converted Sep 6 16:03)
  was older than `Trajectory/TXT/run_a.txt` (exported 18:33), and predated the
  then-uncommitted `.toPose(START_POSE)` in `fll_run_template.py`. The hub was
  running a 7.9 s run; the template described a 15.6 s one.
  - Re-ran `tools/txt_to_py.py Trajectory/TXT/run_a.txt` in the quick-start repo.
    `run_a.txt` was checked first and is byte-identical to a fresh export of the
    current template, so it did not need re-exporting.
  - Committed the pending edits to `fll_run_template.py` and
    `fll_trajectory_example.py`. The edit to
    `pythfinder/Images/Robot/fll_robot_team.png` is still uncommitted.
  - *Done:* `traj_run_a.py` has `COUNT = 2607`, 2607 states at 6 ms (15.6 s),
    15642 bytes on the hub.
- [x] **0.2 Start a branch.** `web-planner`, off `bioglow-field-build-script`
  rather than `main`: the season's field and the measured robot geometry live on
  that branch, and step 1.1 has to capture the real robot. `main` is 11 commits
  behind. Whether that branch reaches `main` is a separate decision.

---

## Phase 1 — a headless core

Goal: `build_run(run_description) -> result` works in a Python with **no pygame,
matplotlib or screeninfo installed**, and produces byte-identical output to
today.

- [x] **1.1 Capture golden outputs *before* changing anything.**
  - `pytest` added as a dev dependency.
  - `tests/golden_runs.py` holds 19 runs covering `inLineCM` (forward,
    backward, merged consecutive), `wait` (merged), `turnToDeg` (both
    directions and reversed), `toPoint`, `toPointTangentHead`, `toPose`,
    `toPoseTangentHead`, `toPoseLinearHead`, `reversed = True`, relative
    displacement and temporal markers including a negative one, absolute
    markers, a constraints marker, an interrupt marker, and the
    `fll_run_template.py` run at both 6 ms and 1 ms per state.
  - `tests/regenerate_goldens.py` rewrites them; `tests/test_goldens.py`
    compares byte-for-byte and points at the regenerate command when they
    differ.
  - *Done:* 24 tests pass. `tests/golden/template_run.txt` is **byte-identical
    to `Trajectory/TXT/run_a.txt` in the quick-start repo**, the file currently
    on the hub, so the reference set is anchored to the real robot.

  **Found while doing this:** on a tank drive the heading variants are not
  distinct. `PointSegment` and `PoseSegment` force `tangent = True` and
  `linear_head = False` whenever the chassis is `NON_HOLONOMIC`
  (`pointSegment.py:34`, `poseSegment.py:35`), because a robot that cannot move
  sideways must point along its line of travel. So `toPoint` ==
  `toPointTangentHead`, and `toPose` == `toPoseTangentHead` ==
  `toPoseLinearHead`. Only `reversed`, and the final turn `toPose` adds, change
  the motion. This is asserted in `test_heading_modes_collapse_on_a_tank_drive`
  and it changes what step 2.4 should offer.

- [x] **1.2 Remove the tiny imports.**
  - `mathEx.py`: `import pygame` gone. The only use was the type hint on
    `pygame_vector_to_point`, now quoted. The function stays where it is, since
    it is part of the public surface and its one caller
    (`Components/robot.py:219`) is pygame code anyway.
  - `PIDController.py`: `pygame.time.get_ticks()` replaced by
    `milliseconds_since_start()`, built on `time.monotonic()` and keeping the
    same meaning (whole ms since the program started). `time` is bound as
    `_time` because this module is star-imported.
  - `Segments/Primitives/generic.py`: matplotlib now imported inside
    `graph_motion_states`.
  - **Also needed, and not in the original list:** `trajectoryGrapher.py`
    imported matplotlib at the top, and `Trajectory/__init__.py` imports the
    grapher, so `import pythfinder` still required matplotlib. It now loads on
    demand through a module-level `mplt` that `_load_matplotlib()` fills in, so
    all ten call sites stay as they were.
  - *Done:* 24 tests pass, goldens unchanged to the byte. `import pythfinder`
    no longer loads matplotlib.

  Note the limit of this step: importing any submodule still imports
  `pythfinder/__init__.py`, which imports pygame and `core`, so the package as a
  whole still needs pygame. That is step 1.3's job, and only then can the
  headless import be tested end to end.

- [x] **1.3 Split robot constants from UI constants.**
  - `pythfinder/Trajectory/robotConfig.py` holds `RobotConfig` (`kinematics`,
    `constraints`, `REAL_MAX_VEL`, `MAX_POWER`, plus the drawing dimensions) and
    `to_motor_power(velocity)`. It imports nothing but maths.
  - The team's measurements moved there, and `FLL_ROBOT` describes the robot.
    `constants.py` imports them back under their old names, and the FLL preset
    is **built from `FLL_ROBOT`** rather than repeating the numbers — so the
    unchanged goldens prove it reproduces the robot exactly.
  - The font check became `check_font_available()`, called from
    `Simulator.__init__`. Importing the library no longer needs the font; a
    missing font still raises `FONT NOT FOUND`, verified by faking its absence.
  - *Done:* 24 tests pass, goldens byte-identical. The simulator opens, reports
    the preset as 64.3 cm/s and 16 cm track, follows a run to the right pose and
    draws.

  **The image loads were deliberately left alone.** The step originally asked
  for them to be deferred as well. Measured first: 88 references across four
  files (66 in `mainMenu.py`), 130 load-and-scale calls, and 13 modules
  star-importing `constants.py` — so the names cannot be made lazy without
  rewriting every call site. It would buy about 1.5 s of desktop start-up and
  nothing for the browser, which cannot import `constants.py` at all
  (module-level `pygame.Color`, `pygame.transform`). Decided against; revisit
  only if the simulator ever feels slow to open.

  **Left for 1.4:** `to_motor_power` now exists both on `RobotConfig` and at
  `Components/robot.py:103`. The duplicate goes when the generator switches to
  taking a `RobotConfig`.

- [x] **1.4 Builder and generator take a `RobotConfig`, not a `Simulator`.**
  - `TrajectoryBuilder(START_POSE, robot = FLL_ROBOT)` builds with no interface
    at all. `TrajectoryBuilder(sim, start_pose, preset)` still works exactly as
    before — a `Pose` where the simulator usually goes is what tells them apart.
  - `TrajectoryGenerator` takes the robot, not the simulator, and each export
    now has a pure `wheel_speeds_text()` / `chassis_speeds_text()` half plus the
    file-writing wrapper. `Trajectory.text()` exposes it, which is what the
    browser will download instead of writing a file.
  - `Trajectory(states, markers, robot, sim = None)`. The follower and grapher
    are imported *inside* `follow()` and `graph()`, so importing this module no
    longer drags in `core` or matplotlib.
  - `follow()` now takes the simulator first — which is what README line 256 and
    both team scripts already passed, landing in `perfect` by luck. A bool in
    that position still means the old `follow(perfect, wait, steps)` call and
    shifts every argument along.
  - The duplicated `to_motor_power` is gone: `Components/robot.py` delegates to
    `RobotConfig`, so the exporter and the simulator cannot drift apart.
  - *Done:* 43 tests pass. Every golden run exports byte-identical text when
    built with no simulator, checked by `test_builds_without_a_simulator`. The
    real `fll_run_template.py --export` still writes exactly the bytes on the
    hub.

  **Behaviour that changed on purpose:** the robot is captured when the builder
  is created, instead of being read off `sim.constants` at export time. Building
  a second trajectory with a different preset can no longer change what an
  already-built trajectory exports.

  **Compatibility note:** `Trajectory(...)` itself is constructed differently
  now. Only the builder does that, and team scripts use the builder, but a
  script constructing one by hand would need updating.

- [x] **1.5 One-step hub module.**
  - `pythfinder/Export/hubModule.py` packs a run into the hub's format and
    renders the module text. `Trajectory.hub_module(name, steps)` returns it, so
    no `.txt` has to exist first and a browser can hand over a finished file.
  - Both exports are now built from one `wheel_speed_groups()` walk in the
    generator, so the `.txt` and the module cannot describe different motion.
  - The powers must be rounded to two decimals *before* being scaled by 100.
    That is what the `.txt` writes and therefore what the hub has always been
    fed; scaling the unrounded value shifts the occasional unit.
  - Tank only. A robot without exactly two drive wheels raises a clear error
    rather than writing a file the hub would misread — the format carries two
    motors per state.
  - *Done:* 64 tests pass. The generated module matches
    **the `traj_run_a.py` actually on the hub**, and matches `txt_to_py.py` run
    against all 19 golden exports (those cases skip if the quick-start repo is
    not checked out). A built wheel contains the new subpackage.

  **One deviation from "byte-for-byte":** the first line differs, because it
  says which tool wrote the file — ours does not claim to be `txt_to_py.py`.
  The tests compare everything after it, which is all the data the hub reads.

- [x] **1.6 Diagnostics as data.**
  - `Trajectory/diagnostics.py` holds `Diagnostic(level, message, step,
    suggestion, time_ms)`, with `as_dict()` for the browser. The builder
    collects them on `self.diagnostics` and hands them to the trajectory; it
    still prints them, so the desktop behaves as before. Set
    `builder.print_diagnostics = False` for quiet.
  - Covered: an action past the end of its step, an action counted back from
    the end to before the step starts, an action outside the whole run, an
    empty run, and the robot going off the mat.
  - Messages name the step and say what to do: *"an action 80cm into this step
    was dropped, because the step only goes as far as 10cm — try: put the
    action before 10cm, or make the step longer."*
  - **The mat check is new.** `Trajectory/field.py` holds `Field` and
    `FLL_FIELD`, and `constants.py` now takes the table size from there, so it
    is written down once. The builder rotates the robot's four corners along
    the path — every fifth state, since at full speed the robot covers about
    3mm in 5ms — and reports the worst excursion with the step and the time it
    happens. The simulator path measures against the preset's own image size,
    so the FTC field works too.
  - *Done:* 71 tests pass, goldens byte-identical, and the simulator still
    opens, follows and draws.

  **Fixed on the way:** building a run with no steps used to crash with an
  `IndexError`, because an empty trajectory has no last state to read a time
  from. It now reports an error diagnostic and hands back an empty trajectory.

  **Left as an exception:** an int16 overflow in the hub export still raises
  from `hubModule`, because there is no file to hand over — a diagnostic would
  imply the run was usable. Step 1.7 catches it and reports it as an error.

- [x] **1.7 The run description and `build_run`.**
  - `pythfinder/headless.py: build_run(run, pose_every_ms = 20)` takes the run
    as data and returns `ok`, `total_ms`, `poses` (thinned for drawing),
    `markers`, `diagnostics` and `module_text`. Nothing raises: a run a child
    typed wrong is ordinary, not exceptional, so every problem comes back as a
    diagnostic against its step.
  - Marker order works as planned. The action's id is handed over where the
    marker's function goes — never called, but it rides along on the marker.
    The builder sorts markers by time, so the order they come back in *is* the
    order the hub must bind them in.
  - **The structural problem is solved with a lazy `__init__`.** Importing
    `pythfinder` now loads only the planning half; `Simulator` and the rest of
    `core` arrive through a module `__getattr__` on first use. `pygame.init()`
    moved to `constants.py`, the first module that genuinely needs a live
    pygame — it loads images and reads the mouse cursor while being imported.
  - *Done:* 81 tests pass. In a plain system interpreter **with no pygame and
    no matplotlib installed**, `from pythfinder.headless import build_run`
    imports, builds the template run, and produces a hub module identical to
    the file on the robot, with `pygame` never appearing in `sys.modules`. The
    simulator still opens, follows and draws.

  **Two traps, each of which cost a test run here:**

  - A module `__getattr__` has to answer submodule names itself. Importing
    `pythfinder.core` asks the package for the attribute `core`, so answering
    that by importing `core` calls `__getattr__` again, until the stack runs
    out.
  - `pygame.init()` must run before `constants.py` is imported, not before
    `core.py` is. A module's import statements run first, and `core`'s first
    line imports `constants`, which reads the mouse cursor as it goes.

  **Step numbers are translated back.** Consecutive drives in one direction, and
  consecutive waits, are merged into a single segment by the builder, so segment
  numbers drift away from the step numbers a person wrote. `build_run` keeps a
  map and reports each diagnostic against the step as written.

  **The int16 overflow promised in 1.6** is caught here and reported as an error
  diagnostic, with `module_text` set to `None`.

- [x] **1.8 Package it for the browser.**
  - `uv build --wheel` produces the wheel; `micropip.install(wheel, deps = False)`
    installs it in Pyodide, so the pygame and matplotlib dependencies that
    desktop users need are simply skipped.
  - **The wheel had to be slimmed.** The published one is 13.5MB, of which the
    Python code is 0.08MB — 0.6%. The rest is menu images (57%), the
    documentation PDFs (26%) and screenshots (15%), none of which the planning
    half ever opens. `tools/slim_wheel.py` strips those and rewrites the
    RECORD, giving a **0.11MB** wheel for the browser. The PyPI wheel is
    untouched: the simulator still needs its images.
  - `tools/pyodide_check.html` is the page that proves it, and the instructions
    for re-running it are at the top of the file.
  - *Done:* in Chrome, Pyodide loaded in 3.6s, the wheel installed in 1.5s, and
    `build_run` returned `STEPS = 6`, `MARKERS = (1764, 7942)`, `COUNT = 2607` —
    **the same file the hub is running** — in 0.49s on Python 3.13.2. The mat
    diagnostic came through identically to the desktop.

  **Rebuilding a path took half a second** in the browser, against 38ms on the
  desktop: roughly ten times slower, as expected of WASM. Fast enough to rebuild
  as somebody edits, but step 2.2 should debounce rather than rebuild on every
  keystroke.

---

## Phase 2 — the website, minimum version

Goal: plan a run with drive/turn/wait/go-to steps, watch it, and download a
working hub file. No actions yet.

- [x] **2.1 Scaffold `web/`, and the container that serves it.** Vite +
  TypeScript. Keep dependencies minimal; a small UI library such as Preact is
  fine if the step list gets fiddly.
  - A multi-stage `Dockerfile`:
    1. python stage — `uv build --wheel`, then `tools/slim_wheel.py`, giving the
       0.11MB wheel;
    2. node stage — `npm ci && npm run build`;
    3. runtime — nginx serving the built site, the slim wheel, and a **vendored
       copy of Pyodide** (from the npm package or the release tarball). No CDN.
  - A `compose.yaml` next to it, so the host runs
    `git pull && docker compose up -d --build`. Rebuilding the image is the
    deploy; there is no registry unless we later want one.
  - Cache headers matter more than usual: the Pyodide runtime is the big
    download and never changes between releases, so serve it immutable and let
    the small bundle revalidate.
  - **HTTPS is not optional.** A service worker (2.9) and Web Bluetooth (4.7)
    both require a secure context. Cloudflare terminates TLS at its edge, so
    either host gets that for free: on the home machine a `cloudflared` tunnel
    means no inbound port is opened at all, and the tunnel can run as a second
    service in the same compose file.
  - **Let Cloudflare do the gatekeeping**, rather than building a login into the
    page. An Access policy in front of the hostname lets the team in by email
    and keeps everyone else out, and the same policy covers the storage API in
    2.8 if we build it.
  - Check that the edge actually caches the vendored Pyodide: the `.wasm` and
    data files are the bulk of the download, and a cache rule may be needed for
    them. That, not the container, decides how the first load feels from a
    kid's house.
  - *Decision here:* VPS or home-behind-a-tunnel — see *Open decisions*. The
    image is the same either way, so this can wait until the first deploy.
  - *Done:* the built page loads Pyodide from its own origin in 1.8s — against
    3.6s from a CDN in step 1.8 — unpacks the library in 0.1s, and builds the
    template run in 0.6s, reporting Python 3.13.2 and the same `STEPS = 6`,
    `MARKERS = (1764, 7942)`, `COUNT = 2607` the hub is running. Chrome's
    network log shows **8 requests, all to this host**: the page, the bundle,
    five Pyodide files and the wheel.

  **No package installer.** The plan said `micropip.install(wheel, deps=False)`.
  The page fetches the wheel and hands it to `pyodide.unpackArchive` instead: a
  wheel is a zip, this one has no dependencies, and micropip would itself have
  had to be served from the image. One fewer thing to vendor, and the same
  result.

  **The image builds, and the container serves it.** `docker compose up -d
  --build` produces it; the page then starts Pyodide from
  `http://127.0.0.1:8080/pyodide/` in 1.3s and builds the run, and Chrome's
  network log shows nine requests, **every one to the container**.

  Two faults only a real build could have found:

  - **nginx serves `.mjs` as `application/octet-stream`**, because its
    `mime.types` has no entry for it — and a browser refuses to run that as a
    module, while `curl` reports a cheerful 200 throughout. `nginx.conf` now
    names the type for `.mjs` alone; everything else the runtime is made of
    (`.wasm`, `.zip`, `.json`, `.js`) already had one, checked against the
    running container.
  - **`# syntax=docker/dockerfile:1` pulled a frontend image** from Docker Hub
    on every build, and was the first thing to fail when a credential helper
    was missing. Nothing here needs it, so it is gone: the three base images
    are now all the build fetches.

  The two Docker CLI traps that cost the first attempts — Homebrew's `docker`
  without the compose plugin, and a `credsStore` naming a helper that is not on
  the PATH — are written up in `web/README.md`, because anyone with Docker
  Desktop and Homebrew on the same Mac will meet them.

  **Left as it is for now:** a missing file answers with `index.html` rather
  than a 404, because `try_files` falls back to the app. That is right for a
  page with client-side state, but it means a typo'd asset path returns 200 and
  HTML. Worth tightening once there is a real asset list to protect.
- [x] **2.2 Python worker.**
  - `src/worker.ts` owns Pyodide. It says what it is doing while starting
    (`status`), says `ready` once with the Python version, and answers each
    `build` with a `built` or a `failed` carrying the same id. `build_run` is
    kept as a Python callable, so a build is one call rather than a re-import.
  - `src/planner.ts` is the page's side: `build(run)` for one specific run,
    answered with a promise, and `request(run)` for the run as it currently
    stands, answered through `onResult`. `request` waits 150ms for typing to
    stop and never lets builds pile up — a newer run replaces a waiting one,
    and an answer to a superseded request is dropped rather than drawn.
  - `src/types.ts` mirrors the JSON contract from 1.7. It is one half of an
    agreement with `pythfinder/headless.py`; that file's docstring is the
    other.
  - *Done:* in the container, the worker is ready in 4.0s from cold, builds the
    template run in 0.61s, and returns the same `STEPS = 6`,
    `MARKERS = (1764, 7942)`, `COUNT = 2607` as the hub. **Twenty edits as fast
    as the page can make them cause one build**, and its result is the newest
    edit's.

  **The no-stall claim is not yet measured.** The page watches frame gaps while
  building, which is the honest way to show the worker is doing its job — but
  Chrome does not paint a tab that is not on screen, so an automated run
  reports zero frames and the page says so rather than claiming a perfect
  score. Open `http://127.0.0.1:8080` by hand to see a real number.
- [x] **2.3 Field view.**
  - `src/field.ts` holds the convention and nothing else: the mat's size, the
    robot's, and the maps between field centimetres and canvas pixels, carried
    over from `Components/robot.py:106-114`.
  - `src/fieldView.ts` draws the mat and the robot, and lets the robot be
    dragged and turned with the arrow keys (shift for one degree). Every change
    asks the worker for a fresh run through the debounce from 2.2.
  - The mat image is 2172x1238, an aspect of 1.7544 against the table's 1.7542,
    so it can be drawn across the whole field rectangle without distorting.
  - *Done:* the start pose `(-46, -83, 0)` lands inside the red launch arc at
    the bottom left, nose up the field, exactly as the simulator draws it.
    Dragging to a measured point on screen read back **x 4.6, y -3.8** against
    4.5, -3.8 predicted from the mat's pixel extents; three taps of the right
    arrow gave 15°; and the run readout followed each change.

  **The heading convention is clockwise as drawn.** A turn from 0 (up the
  field) toward 90 (to the right) looks clockwise on the screen, even though it
  is a turn from +x toward +y. The canvas rotation is therefore `+head`, plus a
  quarter turn because the robot photo has its nose at the left edge — the same
  `head + 90` the simulator uses. `fll_run_template.py` described this as
  "counter-clockwise", which is true of the axes and misleading about the
  picture; its comment now says which way it looks.
- [x] **2.4 Step list.**
  - `src/runEditor.ts` lists the run as rows, one per builder call: Drive (cm,
    negative for backwards), Turn to (deg), Wait (ms), Go to point and Go to
    pose, the last three with a "backwards" tick. Add, reorder, delete, and
    type into any number.
  - No heading-mode choice and no splines, as decided in 1.1.
  - Selecting a step lights its share of the path. The path itself is drawn
    here rather than in 2.5, because there is nothing to light up without it;
    2.5 still owns playback and the scrubber.
  - *Done:* adding a Drive took the run from 15.6s to 17.7s and lit the new
    leg; moving it up merged it with the drive above (3.2s, and the row below
    reading "joined to the step above"); deleting it un-merged them and put the
    run back to 15.6s. The mat warning re-attributed itself to the right step
    at every stage.

  **The contract grew a `steps` list.** Nothing said *when* each step ran, so
  the page could not light one up. `build_run` now returns `starts_ms` and
  `ends_ms` per described step, and `TrajectoryBuilder.step_ends` became public
  to supply it. A step merged into the one before it reports its start and end
  as the same moment — there is no separate acceleration profile to point at —
  and the row says "joined to the step above" rather than claiming 0.0s.

  **Two things only using it revealed:**

  - **Selecting a turn showed nothing at all.** A turn on the spot has no
    stretch of ground to colour, and most turns are on the spot. It now marks
    the place instead, which is the same treatment merged steps needed.
  - **"Go to pose" ran off the edge of the panel.** Three numbers, a tick, a
    duration and three buttons do not fit one row, so its delete button could
    not be reached. The rows wrap now.

  **A rule for whoever touches the editor next:** the list is rebuilt for
  structural changes only — adding, deleting, reordering, selecting. Typing
  into a number must never rebuild it, or the box being typed into loses focus
  on every keystroke.
- [x] **2.5 Path and playback.**
  - `src/playback.ts` is the clock and nothing else: it walks a time from 0 to
    the length of the run, in real time, and says where it has got to. A run
    that takes 15 seconds on the mat takes 15 seconds here, which is the point
    when the team is trying to fit inside two and a half minutes.
  - Play, pause, a scrubber, and space to toggle. The readout shows the time,
    which step is running, and the pose at that moment; the step's row is
    outlined while it runs.
  - Part-way through a run the robot stands at the playhead and the start pose
    stays as an outline — it is still the thing you drag, and without it there
    is no telling where the run begins.
  - *Verified in the container:* at 7.1s of 15.6s the robot was drawn along the
    path with the start pose outlined, the button read ⏸, the slider had
    advanced, step 4's row was marked running, and the pose read
    `x 29.0 y -62.8 head 90.0°` — which the run's own geometry confirms
    (75cm up from x -46 is x 29, then a turn to 90 and 30cm along +y from
    y -83). Seeking to the end put the robot home at `x -46.0 y -83.0`, as
    `toPose(START)` requires.

  **A readout bug the end of the run exposed:** the heading there read
  `360.0°`, which is the same heading as 0 and looks like a mistake beside a
  start pose of `0°`. It is normalised now.

  **Honest limit on that last fix:** it is checked by arithmetic
  (`normaliseHead(360) === 0`) and by reading the call site, not by a
  screenshot. The browser stopped accepting synthetic clicks and key presses
  part-way through this step — in a fresh tab as well, after the same actions
  had worked minutes earlier — so the 0° readout and the space binding have not
  been seen working. Worth a glance next time the page is open by hand.
- [x] **2.6 Problems panel.**
  - Each problem now sits on the step that caused it, with its suggestion, and
    that row gets a red edge. A warning about step 4 belongs on step 4, not in
    a list at the bottom that nobody reads. Only run-wide problems — the ones
    with no step to sit on — stay in the panel below.
  - Anywhere the robot hangs off the mat is marked in red on the path.

  **The page works out the off-mat stretches itself**, rather than asking for
  them: the worker's warning says when the *worst* moment is, not how long the
  trouble lasts. The geometry is the same either way — four corners turned to
  face the way the robot is going — and it is computed once per build, because
  playback redraws sixty times a second.

  **Two rounds of guessing, settled by measuring.** The mark would not appear.
  I assumed the excursion was too brief to survive the 20ms thinning of the
  poses, and then that a thin line was hiding under the sprite. Reading the
  canvas pixels directly showed **zero** of the marker's colour, and running
  the page's own range-finding over real pose data showed it was working
  perfectly: two ranges, at t 14001-14401ms and t 14661-14961ms, each spanning
  **0.00cm** — the robot turning on the spot at the edge of the table. The
  marks were being drawn at the robot's own position, before the robot, and
  painted over.

  So they are drawn after the robot now, and ringed wide enough to clear it.
  The same pixel probe went from 0 to 1131 pixels of `#ff1744`, clustered on
  the launch area where the pirouette happens.

  **The lesson worth keeping:** a marker that lands where the robot stands is
  the normal case here, not the exception — turning on the spot at a table edge
  is how an FLL run usually misbehaves. Step 2.4 learned the same thing about
  selecting a turn.
- [x] **2.7 Download.**
  - A name box, a Download button, and a readout of what the run costs the hub.
    `src/download.ts` holds the three pieces: the name check, the size, and
    saving the file.
  - **The name is checked as a Python identifier**, because the hub imports the
    file by name — `import run_a`. A team member who types "Run 1" or "left
    side" would otherwise find that out on the hub, at a competition. Empty,
    leading digits, spaces and Python's own words are each refused with a
    reason, and the button is disabled until the name is usable.
  - The button is also disabled while the run has an error, rather than handing
    over a file that cannot drive.
  - *Verified in the container:* `run_a` enabled, reading "2607 states, 15.3KB
    on the hub"; `2fast`, `left side`, `import` and empty each disabled with
    their own message; `run_b` enabled again. The module's docstring follows
    the name box, and 2607 x 6 bytes is exactly the 15.3KB reported — the
    readout is the hub's memory cost, not the 61KB of Python source that
    carries it.

  **Done on the robot.** A run planned in the browser was downloaded, added to
  `runs.py`, and driven on the hub — so the whole chain holds end to end:
  plan in a page, build in Pyodide, download, upload at code.pybricks.com,
  drive.

  It dropped into the existing convention without waiting for 3.2: the file is
  data only for now, but it exposes exactly the four names `Trajectory(module)`
  already reads, so `import run_a` and `Trajectory(run_a)` is enough to drive
  it. What 3.2 adds is the attachment motor code and a `run()` of its own, not
  the ability to drive at all.

  **What that run did not prove.** It was planned with no actions —
  `MARKERS = ()` — because the page cannot add one until 3.2. So the browser's
  path reached the robot and drove, but **no marker from the planner has ever
  fired on the hub**: every marker test so far has been against the older
  hand-made export, or under CPython stubs. The first hub test of 3.2 must
  include an action of each kind, or that gap simply moves forward one step.
- [x] **2.8 Save and load.**
  - `src/store.ts` does three separate jobs: autosaving the run in progress,
    keeping a named list to pick between, and export/import as a `.json` file
    for carrying to another laptop.
  - Autosave happens on every change rather than on a button, because the
    change somebody loses is always the one they did not think to save.
  - Every read is defensive. Browser storage can be full, switched off, or
    holding something an older version of this page wrote, and none of those is
    a reason for a team member to lose their run: a file that is not a run is
    refused by name rather than loaded as rubbish.
  - *Verified in the container:* edits tracked into storage; Save listed the
    run and re-opening it restored the saved values over newer edits; Delete
    removed it; the export payload parsed back as a run, and `{"hello":1}`,
    `[1,2,3]` and `null` were all refused. Then the real test — **reload the
    page and the run comes back**: name, all five steps, the edited 137cm and
    the start pose.

  **A bug the first round-trip found:** autosave only ran inside `rebuild()`,
  which edits call — so a run that was opened and *left alone* was never
  written down. That is exactly the run somebody loses when they close the tab
  on their way out. The page now saves what is on screen at start-up too.

  **Seen in passing:** with the first step stretched to 137cm the run runs off
  the top of the table, and the off-mat marking from 2.6 drew a long red
  stretch with a 45.7cm warning on the step that caused it. Until then that
  path had only been exercised against a 0.7cm pirouette.
  - **Built, revised twice: once for a hostless deploy, once for a
    network that could not reach that host.** First landed as Cloudflare
    Pages Functions over a KV namespace — no container to mount a folder in
    once 2.1 chose Pages, no Access identity to key it by once the team
    turned out to have no email (see the gating decision below). Then moved
    again once it turned out the team's own network allows
    `*.firebaseapp.com` but not `*.pages.dev` at all, which forced the actual
    hosting question, not just the storage question — see the "which host
    reaches the team" row in *Open decisions*. **Runs now live in
    Firestore, read and written straight from the browser** — `runs/<owner>/
    items/<name>`, no backend of ours in between — with `firestore.rules`
    doing what the Pages Functions used to check by hand. Same design either
    way: "who may overwrite whose run" is answered by a name typed into the
    page, not authenticated, where `<owner>` is whatever a team member typed
    into a "who's driving" box, remembered per browser. It stops Jake
    absent-mindedly saving over Amy's `run_a`, which was the actual problem;
    it does not stop anyone reading or overwriting anyone else's on purpose,
    which the team does not need it to, having chosen to skip gating
    entirely. The "all saved runs" mentor view is a Firestore
    collection-group query across every owner's `items` — the one addition
    beyond the plan's own sketch, for a mentor to see the whole team's saved
    work. Browser storage stays the fallback exactly as planned: every call
    in `store.ts`'s remote functions is best-effort and fails closed to
    local-only, so a flaky host is a reason a run does not follow you to
    another laptop yet, never a reason the planner stops working.
- [x] **2.9 Work without the host.**
  - `web/public/sw.js` keeps two caches: a shell for the page and its bundle,
    replaced on every deploy, and a heavy one for Pyodide, the wheel and the
    pictures — 12.7MB that does not change within a release. Bumping the
    worker's `VERSION` throws away the shell and keeps the heavy things, so a
    deploy costs kilobytes rather than another 13MB over school wifi.
  - Only same-origin, non-redirected 200s are stored, so an expired Cloudflare
    Access session cannot be filed away as if it were the app.
  - nginx serves `/sw.js` with `no-cache`: a stale worker keeps control of the
    page and would go on serving last week's planner after a deploy.
  - *Done:* **container stopped, page reloaded, and the planner still opened,
    started Python and built the full run** — 15.6s, five steps, the mat
    warning on step 5, and the download button live. `docker compose ps`
    showed `Exited (0)` and nothing was listening on the port.

  **The bug that would have wasted a competition:** caching only on fetch left
  the hashed bundle out. A worker takes control *after* the page load that
  starts it, so a first visit never passes its own `/assets/index-HASH.js`
  through the worker — the planner would cache 12.7MB of Pyodide and then
  refuse to open for want of 21KB of script. The worker now reads the page
  during install and precaches whatever it names.

  **And a test that lied:** a `fetch("/index.html", {cache: "no-store"})` from
  inside the page reported the host as reachable while the container was
  stopped. `no-store` governs the browser's HTTP cache, not the service worker,
  which answered from its own. A page controlled by a worker cannot tell
  whether its host is up; that has to be checked from outside.
  - *Done when:* the container is stopped, the page is reloaded, and a run can
    still be planned, checked and downloaded.

---

## Phase 3 — attachment actions

Goal: kids attach motor actions to a step, and the downloaded file contains
working, correctly ordered marker functions.

- [x] **3.1 Hub-side convention (quick-start repo).** *Driving on the hub, at
  the fourth attempt.* The downloaded file
  should be self-contained:
  ```python
  # run_a.py  -- generated by the web planner, do not edit
  from trajectory import Trajectory

  STEPS = 6
  MARKERS = (1764, 7942)
  COUNT = 2607
  DATA = (...)

  def _action_1(core):      # step 1, 35 cm in: Left arm down
      core.leftTask.run(500)

  def _action_2(core):      # step 4, 1 ms before the end: Left arm up
      core.leftTask.run(-500)

  def run(core):
      t = Trajectory.fromValues(STEPS, MARKERS, COUNT, DATA)
      t.withMarkers((lambda: _action_1(core), lambda: _action_2(core)))
      t.follow(core)
  ```
  so that `runs.py` needs only `import run_a` and `run_a.run(core)`.
  - `Trajectory.fromValues(steps, markers, count, data)` is in the hub's
    `trajectory.py`. It builds a `_Values` holder and goes through `read()`, so
    the two ways of building a trajectory share all their behaviour rather than
    growing apart. The self-reference problem is sidestepped rather than
    solved: the module passes its values, not itself.
  - `example_run.py` is a hand-written run in the new shape, four states of
    nonsense data so the shape is legible.
  - The quick-start README documents it, next to — not instead of — the
    existing two-file way, which is still the only way to drive a run until the
    planner generates the new one in 3.2.
  - **`runs.py` is left alone.** It has uncommitted changes of the team's in
    it, and switching it over buys nothing until 3.2 exists.

  *Checked in CPython, with Pybricks stubbed* (`trajectory.py` imported for
  real, a fake clock so a 15s run takes a moment):

  - a trajectory built from values is identical to one built from the module —
    same STEPS, COUNT, TRAJ_TIME, DATA and marker times;
  - driving the hub's own `traj_run_a`, both actions fired **in order**, at
    wheel commands 293 and 1323 against markers at 1764ms and 7942ms
    (÷ 6ms = 294 and 1323; the first fires just before that state's powers go
    out), 2606 commands for 2607 states, motors stopped and drive braked;
  - `example_run.run(core)` bound both actions and fired them in order, with
    the wheels getting the powers its data encodes.

  **The hub found something the stubs never could.** Running `example_run.py`
  on the robot died immediately:

      ImportError: no module named 'struct'

  Pybricks does not ship `struct`, and `trajectory.py` had imported
  `unpack_from` from it since the SPIKE port — so `traj_test` would have failed
  the same way. The whole data format was designed around
  `struct.unpack_from` indexing the bytes in place.

  The CPython harness could not have caught it: it imports the real
  `trajectory.py`, but CPython *has* `struct`, so that line always resolved.
  A stub stands in for the thing it replaces, never for the thing that is
  missing.

  Fixed in the quick-start repo: `ustruct` first (MicroPython's name for it),
  then `struct`, and failing both the three little-endian int16 are read
  straight out of the bytes by hand. The decoder is chosen once at import, not
  per iteration of the follow loop. Checked against the hub's own
  `traj_run_a` — all 2607 states decode identically either way, 888 of them
  carrying a negative, and the int16 extremes are right; with both modules
  hidden the full run still drives and both actions fire in order.

  **Then it found a second one:** `math_ex.py` failed on `import math`, taking
  `trajectory.py` with it. Pybricks provides `umath`, so that is tried first
  and plain `math` second — the same shape as `ustruct`.

  **Swept the rest rather than wait for a third.** Every other file in the
  quick-start imports only `pybricks` or something local; `math_ex.py` and
  `measure_max_velocity.py` were the only two reaching outside. So there is no
  third module of this class waiting, which is worth knowing before walking
  back to the robot.

  Re-checked with both `math` and `struct` hidden and `umath` standing in: the
  full run drives, 2606 wheel commands, both actions in order, and
  `example_run` moves its arm twice.

  **Fourth attempt: it drives.** The three things the stubs could not answer
  are answered, all at once, by watching it work:

  - MicroPython accepts the `@staticmethod` on `Trajectory`;
  - the `lambda` closures over `core` behave, so the actions reach the right
    robot;
  - the timing holds on real hardware — the arm moves twice, and the robot
    returns to where it started.

  The shape is settled, which is what 3.2 needs: it generates files in exactly
  this form.

  **Third attempt: it loaded cleanly and did nothing** — which was a fault in
  the example, not in the library.

  - `example_run.py` defines `run(core)` and nothing calls it. Imported from
    `runs.py` that is correct; run directly as the program, which is the
    obvious way to try it, it defines two functions and exits. It has a
    `__main__` guard now, with `Robot()` built inside the guard so importing it
    still costs nothing.
  - Its data was four states of nonsense — **24 milliseconds** of driving, with
    the two arm commands 6ms apart. Nothing anybody could see. The file was
    written to be readable and forgot it had a job to do on a robot. It now
    carries a real 4.3 second run: forward 25cm dropping the arm 8cm in, half a
    second still, then back to the start raising the arm at the end.

  The ports in `config.py` were already correct when that run sat silent, so
  the silence really was those two faults and not the wiring. (The port layout
  was remapped separately — wheels to E/A, task motors to B/F, sensors to C/D —
  read off the build.)

  **The pattern worth remembering:** every one of these was invisible here and
  obvious in seconds on the robot. Firmware that renames the standard library
  cannot be stubbed for — a stub reproduces what a module *does*, never what the
  platform *lacks*. And a test fixture small enough to read is often too small
  to prove anything: four states passed every check here and was unobservable
  there.
  **Two kinds of action block, decided with the team.** A run needs both, and
  they are different things rather than two settings of one thing:

  - **Parallel** — attached to a motion step, fires at a moment, the robot
    keeps driving. This is what a marker already is. Only motor calls that
    return at once may be offered: `run(speed)`, `stop()`.
  - **Sequential** — its own step. The robot stops, the arm runs *to
    completion*, and the next step begins after it. Only calls that end make
    sense here: `run_angle`, `run_target`, `run_until_stalled`.

  A step between two drives brings the robot to a standstill on its own —
  every segment decelerates to zero, which is why consecutive drives are
  merged — so a sequential step gets its stationary robot without any new
  motion maths.

  **How the waiting is done (approach A, chosen over splitting the run).** The
  arm step is a wait segment plus a marker that runs the motor with
  `wait=True`. The hub has no threading, so that blocking happens on the follow
  loop; `trajectory.py` now discounts time spent inside a marker from the path
  clock, so nothing is skipped. The alternative — splitting the run into
  several trajectories with the arm movements between them — is conceptually
  cleaner but changes the file shape that was just proved on the robot, and the
  contract `build_run` returns.

  **The cost of A, worth saying out loud:** the planner can only *estimate* how
  long an arm step takes, from its speed and angle, so the run length on screen
  is an estimate wherever a sequential step appears. The robot genuinely waits
  either way; only the prediction is approximate, and it should say so.

  **The Python half is done.** `armStep` becomes a wait segment sized by
  `angle / speed`, with its action at the moment the robot comes to rest;
  `hubModule` now emits `_action_N(core)` functions and a `run(core)` binding
  them in firing order, each guarded against an attachment that is not plugged
  in. 91 tests pass, seven of them written before the feature.

  **Two faults the tests-first order caught, both invisible otherwise:**

  - **Consecutive arm steps fired together.** They merge into one wait segment,
    so both actions landed on the same millisecond and were bound in whichever
    order they came out — the arm told to do two things at once, in the one
    step type whose entire purpose is that one follows the other. Each now
    starts where the previous finished.
  - **The merged second step reported zero length**, which tells a team member
    that a step the robot genuinely waits for is free. Merged *drives* still
    report no time of their own — two drives really are one acceleration
    profile — but merged arm steps take their own share.

  **The golden had to be split, not rewritten.** The template run has actions,
  so its module now carries code the hub fixture predates. The data is still
  compared against that fixture line for line — those are the numbers the robot
  drove — and the code section is asserted separately. (My first attempt at
  splitting cut the file at the first `def` or `from`, which truncated the
  generated module to its docstring, because the import sits directly under it.
  The constants are picked out by name now.)

- [x] **3.2 Action blocks.** *Both kinds working in the browser, generating
  real hub code — not yet driven on the robot.* Attach to a step at "X cm in", "X ms in", or
  "X before the end" (negative values, as the builder already supports).
  Offered blocks only use non-blocking calls, because markers run inline on the
  hub's drive loop:
  - Run motor at speed → `run(speed)`
  - Turn motor by angle → `run_angle(speed, angle, wait=False)`
  - Run motor to angle → `run_target(speed, angle, wait=False)`
  - Stop / brake / hold motor

  Pick the motor from `leftTask` / `rightTask`, labelled with team-chosen names
  ("Left arm"). Each action appears as a marker dot on the path and fires
  visibly during playback.

  **The browser half was being judged by a two-day-old library.** Both blocks
  render — a "Move arm" adder, and "+ action while driving" on motion steps but
  correctly not on a wait — yet the arm step came back marked with a problem:

      'armStep' is not something the robot knows how to do
      — try: use one of: drive, wait, turn, toPoint, toPose

  That list is `STEP_TYPES` *without* `armStep`: the page was running the
  library from before the feature existed. The container was innocent — it
  serves 113,519 bytes with `armStep` present, read out of the wheel rather
  than inferred — while the browser held 111,014 bytes from the day before.

  **The service worker had pinned it, and no reload could shift it.** The wheel
  sat in `planner-heavy`, which is cache-first and which no `VERSION` bump ever
  clears, because that cache was designed for things that do not change between
  releases: Pyodide, the mat, the robot. The wheel looked like one of them —
  fetched once at start-up, small next to 13MB — but it *is* PythFinder, so it
  changes whenever the Python half does. Worse, `fetch(url, {cache: "reload"})`
  returned the stale copy too: `cache: "reload"` governs the browser's HTTP
  cache, and a worker answers before the network is consulted at all. Short of
  clearing site data by hand, that browser could never have received a fix.

  Fixed by moving the wheel to the shell: replaced on every deploy, still
  cached for a gym with no host (110KB, against the 13MB that stays put). The
  fetch handler picks a cache by *name*, so the old entry would have gone on
  answering even under the new policy — `activate` deletes it, which is what
  actually frees a browser already holding one.

  **`activate` also re-fetches the wheel, for a gap the move did not close.**
  The shell is only discarded when `VERSION` changes, and `VERSION` lives in
  `sw.js` — so a deploy that changes *only* the Python half ships a new wheel
  while the worker stays byte-identical, `update()` finds nothing to install,
  and the browser keeps the library it had. Unlike everything else recorded
  here, that one is reasoned rather than witnessed: I thought I had caught it
  happening, and the reading turned out to be a probe racing a reload. The
  guard is kept because the argument holds on its own; the claim to have seen
  it is withdrawn.

  **The same shape as the `struct` failure, one level out.** There the harness
  had a module the hub lacked; here the tests had a library the browser lacked.
  Both times everything local passed while the only environment that matters
  ran something else, and both times the answer was to read what that
  environment actually had rather than trust that a build implies a delivery.

  **Then the fresh library dropped every action the button makes.** With the
  real wheel in place, a parallel action added by clicking "+ action while
  driving" was still discarded:

      an action 0.0cm into this step was dropped, because the step only
      goes as far as 75.0cm

  Not staleness this time. `addAction()` defaults to `at: { cm: 0 }` — the
  moment the step begins, the only default that is sensible whatever the step's
  length — and markers are placed by an **open** interval test, so one landing
  exactly on a segment's first or last state counts as outside it. Reproduced
  away from the browser: `0.5`, `1`, `20` and `74` cm all survive a 75cm step;
  `0` and `75` are dropped. The same open test rejects `ms: 0`, and `-40cm` on
  a 40cm step (counting back to the start).

  It is worse than a warning, because the file still downloads: the generated
  module carries `MARKERS = ()`, so the action reaches the robot as nothing at
  all. A team member sees an arm that does not move, with a working-looking
  file in their hand.

  **Two gates, not one** — a fix to either alone leaves half the cases broken:

  - `trajectoryBuilder.py:506`, on displacement, which `cm: 0` fails;
  - `generic.py:173`, on time, which `ms: 0` fails without ever reaching the
    first.

  The shared helper `in_open_interval` is the wrong place to fix it: its other
  callers are menu code (`presets.py`, `buttons.py`) with no stake in markers.
  The three callers of `time_in_segment_segm_time` are all marker placement,
  and `time_in_segment_traj_time` has none, so the blast radius is this
  feature.

  **Why the fixtures never caught it.** `test_editor_shapes.py` uses `cm: 20`,
  and every hand-written run in the suite picks a comfortable number in the
  middle. The one value a team member gets for free, by clicking the button,
  was the one value never tested — the same lesson as the four-state fixture in
  3.1, arriving from the other direction.

  **A wrong turn of my own, recorded because the reasoning was the fault.**
  My first attempt guarded the time gate with `if time < 0: return False`,
  reasoning that `normalize_segm_time` *wraps* negatives (`total_time + time
  - 1`) rather than clamping, so they had to be excluded. That deleted a
  marker the robot has actually driven: the goldens dropped from
  `MARKERS = (1764, 7942)` to `MARKERS = (1764,)`, because wrapping is not a
  hazard to defend against — it is precisely how "1ms before the end" is
  implemented, and `markers_relative` pins it with
  `.addRelativeTemporalMarker(-1, _action)`. Twelve tests went red, all of
  them earned. The gate now normalises first and tests what the callers will
  actually index with.

  **`binary_search` cannot return the last index**: it narrows with
  `while left + 1 < right` and returns `left`, so asking for the end of a 40cm
  drive answers with the state before it. Proved away from any trajectory — on
  `list(range(11))` it resolves 0, 1, 5 and 9 correctly and returns index 9
  for target 10. That needed an explicit last-state case.

  **But that was not why the exact end was refused, and I guessed three times
  before printing the number.** I blamed the interval, then a stale `.pyc`,
  then a shadowed import — checking each only well enough to move on. The
  actual value ends the argument at once:

      asked      : 40.0
      states[-1] : 39.99999997400722
      asked - last = 2.6e-08   ->  closed test: False

  A 40cm drive never quite reaches 40cm. The step's own length, the number the
  planner puts on screen, is 26 nanometres past where the profile stops, and
  `in_closed_interval` was right to reject it — my last-state branch sat behind
  a test that had already returned. The fix is a tolerance of 0.001cm, which
  must be coarser than the 3-decimal rounding markers get on the way in
  (`__process_relatives_into_absolutes_displacement`) while segment
  displacements carry full float error. The two sides are quantised
  differently by construction.

  The lesson is the one this project keeps teaching in new clothes: three
  plausible explanations cost more than one `repr()` of the value in dispute.

  With both gates and the tolerance in place: **101 tests pass**, the six new
  boundary cases among them, and the goldens and hub module are untouched.

  **Fixed: an action on a merged step fired in the step before it.** Found
  while measuring the boundary, pinned as failing tests first, then fixed:

      cm: 15 on the second of two 30cm drives  ->  1042ms
      cm: 30 on the second of two 30cm drives  ->  1584ms
      cm: 30 on a single 60cm drive            ->  1584ms

  The last two being identical was the whole bug. Consecutive drives merge into
  one profile, and a distance-based action on the *second* drive was measured
  from the start of that profile rather than from where its own step begins, so
  every action attached to it fired during the first — up to three seconds
  early, with no diagnostic at all.

  It was worse for a team than the drop it was found next to. A dropped action
  produces an arm that does not move, which is at least obviously broken; this
  produced an arm that moved confidently at the wrong place on the mat, from a
  file that looked correct.

  **The cause was one thing wearing three faces.** `segment_owner` records only
  the step that *created* a segment, so a merged step's marker was placed
  against a segment belonging to the step before it. Three symptoms, one fix:

  - a parallel action on a merged **drive** fired in the drive before;
  - three merged drives put all three actions on the same instant, and they
    came back `c, b, a` — the hub would have bound them backwards;
  - an **explicit** action on an arm step fired inside the previous arm step,
    because `into_wait` reached only the arm step's own implicit marker.

  `_at_within_step` now moves every action alike from "into this step" to "into
  this segment", accumulating centimetres across merged drives and milliseconds
  across merged waits, resetting wherever the builder starts a new segment.
  Negative offsets are resolved against the step's own length rather than left
  to the builder, which knows only the segment.

  Checked against an independent reference — two 30cm drives versus one 60cm
  drive, which must agree exactly:

      cm: 0   -> 1584 = 60cm@30      cm: -5  -> 2566 = 60cm@55
      cm: 15  -> 2125 = 60cm@45      cm: -30 -> 1584 = 60cm@30
      cm: 30  -> 3167 = 60cm@60      three drives -> 1, 1223, 1945 in order

  **One form is deliberately not covered**, pinned as xfail: a *time* offset
  into a merged drive. `cm` on a drive and `ms` on a wait are lengths the step
  itself declares; when the second of two merged drives "begins" in one
  acceleration profile is not knowable until the trajectory is built. The
  planner only ever creates `cm` actions, so it is unreachable today — the test
  is there for whoever adds a time field to the action row.

  **Arm steps back to back were mostly right**, which the team will lean on:
  arm down then arm up gives `MARKERS = (1702, 1882)`, two distinct
  `run_angle(..., wait=True)` calls bound in order — `into_wait` was already
  doing that job. What it did *not* cover was an **explicit** action on the
  same arm step: that went straight to the builder unoffset and fired at
  1711ms, inside the previous arm step. Only the implicit marker was ever
  corrected. Both go through `_at_within_step` now, and the same was true of
  two plain `wait` steps in a row. Worth knowing why the
  timeline still looks odd there: `_step_times` hands each merged arm step a
  notional slice, so the second reports `(2060, 2240)` while its marker fires
  at 1882 inside the shared wait segment. The markers are right; only the
  reported window differs, and `main.ts:122` will not highlight a step whose
  window is a single instant, so playback never points at the wrong one.

  **A turn covers no distance, so a cm-based action on one is meaningless.**
  I predicted its states would share a single displacement, making
  `left == right`. They do not, quite: an `AngularSegment` runs
  `19.999997353207014 -> 20.0`, a span of about 2.6e-6 from floating-point
  drift. So the interval admits only that sliver and every real cm value falls
  outside it, while *time*-based actions on the same turn work perfectly
  (`0ms` -> 1701, `-1ms` -> 3250, within a 1700–3250 span). The editor offers
  "+ action while driving" on turns, and the distance field is the only way it
  lets you place one — so that combination can never fire. That is a UI
  question, not a builder patch: a turn needs its action placed in time.

  **The marker offset is the library's own, and stays.** Marker times come
  back one millisecond after the moment asked for — `ms: 0` gives 1, `ms: 500`
  gives 501 — and `tests/golden/markers_relative.txt` opens with `1764 3708`,
  neither a number anyone would invent. The boundary test asserts that
  convention rather than a tidier one; correcting it would move every marker
  time in every file already driven.

  **The hub test that is still owed.** No planner-made marker has ever fired
  on the robot — the run driven in 3.1 had `MARKERS = ()`. `run_actions.py` in
  the repository root is generated for exactly that: 4.5 seconds, 755 states,
  `MARKERS = (1, 2086, 2266)`, one parallel action and a **back-to-back pair**
  of arm steps, which is the operation the team will reach for most.

      _action_1  core.leftTask.run(500)                        at 1ms
      _action_2  core.leftTask.run_angle(500,  90, wait=True)  at 2086ms
      _action_3  core.leftTask.run_angle(500, -90, wait=True)  at 2266ms

  Drive forward 30cm with the arm starting as it sets off; the arm then goes
  down 90° and back up 90° with the robot stationary; then back 30cm. Add it
  to `runs.py` and call `run_actions.run(core)`.

  Four things only the robot can answer, and each has a visible tell:

  - the parallel action fires **at the very start** — the arm should move as
    the robot sets off, not after. This is the `cm: 0` case that was silently
    dropped until the boundary fix, and it has never run on hardware;
  - the two arm steps happen **one after the other**, 180ms apart, not
    together. They share a wait segment, so this is the case `into_wait` and
    `_at_within_step` exist for;
  - the sequential actions **block the follow loop** and the clock discounts
    them, so the return leg should still be 30cm. If the compensation is wrong
    the robot comes back short or long — measure where it stops. Two blocking
    markers in a row is a harder test of that than one;
  - all three fire **in order**, once each.

- [x] **3.3 Custom code action.** A parallel action is now either kind, chosen
  from a small picker on its own row: **Run motor**, the existing picker, or
  **Custom code**, a CodeMirror 6 editor with `core` in scope, for whatever the
  picker cannot say — reading a sensor, counting something, moving two motors
  from one action.

  **Where the two checks the plan asked for actually live.** "Check syntax in
  the worker with `compile()`" turned out to need no new protocol at all:
  `build_run` already runs inside the worker on every change, and `compile()`
  is a plain builtin — Pyodide is CPython, so it behaves exactly as it would
  on the desktop. A `SyntaxError` becomes an error-level `Diagnostic` with
  Python's own message, on the step that has it; the existing `ok` gate that
  already disables the save button for any error did the rest with no new
  plumbing. The blocking-call check (`wait(`, `while`, and `run_angle(` /
  `run_target(` without `wait=False` — the plan named only `run_angle`, but
  `run_target` waits by default for the same reason, per `_call_for`) is
  substring matching, exactly as specified, and comes back as warnings, which
  the existing `.troubled` styling already shows without treating them as
  blocking.

  **The generated code carries no guard.** A picker action gets
  `if core.leftTask is not None:` because the picker names one motor the file
  can check before touching it. Code the team wrote may reach any motor,
  several, or none — there is nothing generic left to check, so it becomes
  the function body verbatim, indented under the def with its own relative
  indentation preserved. Blank code (an action mid-way through being typed)
  becomes `pass # nothing written yet`, the same allowance an unplugged motor
  picker already gets.

  **A message bug the Python test didn't catch, and the browser did.** An
  early version read *"this action's code calls run_angle) without
  wait=False"* — one paren, not two. `call[:-1]` correctly dropped the
  trailing `(` from `"run_angle("`, but the format string still appended a
  bare `)` on its own, and the unit test only asserted `"run_angle" in
  message`, which was true either way. Caught reading the actual diagnostic
  text in the browser, fixed, and the test tightened to the exact wording —
  the same shape as every other lesson this project keeps relearning: an
  assertion loose enough to pass proves less than it looks like.

  **A second bug the design caught before it shipped, not after.** CodeMirror's
  editing surface is a `contenteditable` div, not an `<input>`. The page's own
  Space-bar shortcut for play/pause checked only
  `event.target instanceof HTMLInputElement`, so a space typed while writing
  code would have fallen through and toggled playback instead of being typed.
  Found while designing the integration, before any code shipped; fixed by
  also checking `event.target.isContentEditable`, and confirmed in the browser
  by dispatching a real `keydown` at the focused code editor and checking the
  play icon never changed.

  **One CodeMirror instance per action, kept alive across `render()`.** The
  step list is fully rebuilt on every structural change — adding a step,
  reordering, even switching a *different* action's kind — and the project's
  own rule is that typing must never trigger one of those rebuilds. A fresh
  `EditorView` on every rebuild would have been fine for typing itself, but
  would reset anyone mid-edit in an action nothing structural touched: cursor
  gone, undo history gone, the moment someone elsewhere added a step. Instead
  each view is created once, keyed by the action's own id (ids already have to
  be stable — the hub binds by them), and `render()` re-parents its DOM node
  into whatever new row it built rather than discarding it; a `pruneCodeViews`
  pass destroys the ones whose action no longer exists. Proved in the browser,
  not just reasoned about: typing code, then adding an unrelated step
  elsewhere, left the *same* `.cm-content` DOM node in place with its text
  intact (`sameDomNode: true`).

  The update listener looks its action up by id when it fires, rather than
  closing over the index it was created with — a step can move, or an earlier
  action can be removed, after the view exists, and a captured index would
  then write to the wrong step.

  **Styling is the app's own palette, not CodeMirror's default.** A custom
  `EditorView.theme` sets background, text, caret and selection to match;
  token colours are CodeMirror's stock highlight style, left alone deliberately
  — hand-matching every Python token class to this palette was judged more
  than a first version needs, and the defaults read fine on the dark
  background as they are. `minimalSetup` rather than `basicSetup`: no line
  numbers or gutter for what is usually one to three lines, `EditorView.
  lineWrapping` so a long line wraps rather than scrolling, `indentWithTab`
  added explicitly (CodeMirror leaves Tab free by default, for pages that
  need it to move focus) since a code editor without a working Tab key would
  be its own kind of broken.

  Adds four packages — `codemirror`, `@codemirror/lang-python`,
  `@codemirror/view`, `@codemirror/commands` — and about 110KB gzipped to the
  bundle (21KB before). Checked against the 13MB Pyodide runtime it rides
  alongside, not worth trimming.
- [x] **3.4 Python view.** A collapsed `<details>` panel, "Python", below the
  download button: two read-only boxes, each with its own Copy button.

  **"The generated `run()`"** turned out to mean the download's own code, with
  its payload elided — not a rewrite. `hub_module_text`'s assembly was split
  into a shared `_module_text(heading, steps, markers, count, data_block,
  actions)` that both the real export and this view call, differing only in
  what `data_block` is: the real bytes, or one line saying how many states
  were elided. Everything else — docstring, `STEPS`/`MARKERS`/`COUNT`, every
  `_action_N`, `run()` itself — is the identical text, by construction, not by
  care taken to keep two things in sync. `tests/test_python_view.py` checks
  this directly: split both texts on `DATA = (`, and everything after must be
  character-for-character the same.

  **"The equivalent `TrajectoryBuilder` chain"** is new synthesis: one
  `.method(...)` line per described step, matching `fll_run_template.py`'s own
  idiom (`TrajectoryBuilder(sim, Pose(...), FLL_FIELD)` — the constructor form
  "team scripts have always used", not `build_run`'s sim-free one) closely
  enough to paste straight into that template's `build(sim)`, replacing "EDIT
  ME 2". The pose is written out in full rather than naming `START_POSE`, so
  pasting it is correct even when the file's own `START_POSE` is something
  else. Every action becomes `lambda: print("<label>")`, whatever kind it is —
  the template's own docstring says a marker only ever runs in the simulator,
  which has no motors to call, so the real code has nowhere to go here; it is
  the other panel.

  **The offset arithmetic is shared, not re-derived.** `chain_blocks` is built
  inside `build_run`'s own loop, using the exact `at` that `_at_within_step`
  just computed for the real marker — not a second pass re-deriving offsets
  from the step list, which would have been a second place for the 3.2 bug to
  reappear once real code exists to paste it into. Proved rather than assumed:
  `tests/test_python_view.py` takes the emitted chain, swaps its one
  desktop-only line for the sim-free constructor, `exec()`s it through the
  real `TrajectoryBuilder`, and checks the resulting trajectory's time and
  marker times against `build_run`'s own numbers for the identical steps — on
  the template run, on the merged-drive case 3.2 fixed, and on two arm steps
  in a row. Only the method-name table (`_chain_step_line`) is a second
  writing of anything, and it is the stable, rarely-touched half.

  A quoted label (`the "big" arm`) becomes a Python string literal, so it has
  to survive being one — escaped rather than trusted, and checked by actually
  running the result rather than inspecting the escaped text.

  Plain `<pre>`, not a second CodeMirror: the plan says *read-only*, and a
  syntax-highlighted editor component earns nothing back for text nobody
  types into. Framed to match 3.3's editor box so the two read as the same
  kind of thing. Copy tries `navigator.clipboard.writeText` and falls back to
  selecting the text when the Clipboard API is refused (no secure context, or
  simply declined) — still one paste away, not a dead button.

---

## Phase 4 — polish

Order these after watching the kids use phase 3.

- [x] **4.1** Drag waypoints on the field to edit Go-to steps directly.
  *Started ahead of the plan's own "order these after watching the kids use
  phase 3" note — nobody has, yet.* One draggable handle per `toPoint`/
  `toPose` step, numbered to match its row, extending the drag machinery 2.3
  already built for the start pose rather than inventing a second kind.

  **Waypoints first, robot second, at pointer-down.** A `toPose` step that
  returns to the launch pose — the commonest last step in a run — puts its
  own target right where the robot starts. Checked the other way round, that
  common case would be unreachable: the robot's footprint is far bigger than
  a waypoint's grab radius, so missing a waypoint by a few cm still finds the
  robot underneath it, but a waypoint sitting on the robot would never be
  reachable if the robot claimed the click first.

  **Drawn after the robot, for the same reason.** This project has now logged
  the mistake of drawing a marker before the thing that can cover it twice —
  the off-mat marks in 2.6, and the merged-drive comment in 3.2's fix. A
  waypoint under an opaque robot sprite would be both invisible and
  unclickable exactly where it is most likely to sit.

  **One source of truth, not two.** A dragged waypoint moves through
  `RunEditor.setStepPoint`, the same object typing an x into the step list's
  own box already mutates — dragging does not maintain a parallel copy of
  the run that could drift from what typing produces. `FieldView` still
  holds a short-lived local echo of the point *being* dragged, matching
  `onPoseChange`'s own pattern, but only because the field cannot wait a
  pointer-move on an async round-trip to redraw smoothly; `applyWaypoints()`
  in `main.ts` is the one place waypoints are ever recomputed from the run,
  called from `rebuild()` itself so a typed edit and a dragged one refresh
  the same way, rather than from every place that happens to change one.

  I drafted a version of `setWaypoints` that merged an in-flight drag against
  incoming data to avoid a snap-back — solving a problem that, traced through
  the actual call chain, cannot happen: `applyWaypoints()` runs synchronously
  inside `rebuild()`, which runs synchronously inside the same pointer-move
  handler that started it, so nothing arrives stale. Removed before it shipped,
  once tracing the sequence made that clear — the kind of correctness a
  comment can assert but only reading the actual order of calls can prove.

  Checked by dragging a real waypoint with the mouse: the step list's x/y
  updated to match the field's own readout exactly (`20.5, 44.4` both
  places), the path re-routed and re-timed through a real rebuild, and the
  marker read orange only once its row was actually selected. Checked the
  other direction too: typing a coordinate into the step list moved the
  marker on the field, not only the other way round.
- [ ] **4.2** Robot settings panel (track width, max velocity, centre offset,
  speed limits, sprite), behind a simple mentor toggle.
  *Superseded by 5.3: several named robot profiles, addable by anyone.*
- [ ] **4.3** Launch-area presets and snapping for the start pose.
  *Superseded by 5.3: named start positions, addable from the field.*
- [ ] **4.4** Overlay several runs at once, to check they do not collide with
  each other's missions.
- [x] **4.5** Speed-limit (constraints marker) blocks for slow, careful
  sections. *Pulled ahead of 4.1-4.4 — a mission this year needs the robot to
  slow down to complete it correctly.*

  The library already had this — `addRelativeDisplacementConstraints`, proven
  by the `constraints_marker` golden — it had just never been reachable from
  a described run. **Checked before building anything:** setting a constraint
  changes the robot's planned speed ceiling from that point *forward for the
  rest of the run*, with no automatic reset
  (`__process_relative_constraints`, `self.CONSTRAINTS = the_chosen_one.
  constraints`). A "speed limit" is therefore always two markers wearing one
  name — one that slows down where it starts, one that restores normal speed
  where it ends. Asked which shape the block should have before writing any
  of it: within one step, both ends on the same block, rather than two
  independent markers a team member has to keep paired up across steps
  themselves. Both markers are placed through the exact `_at_within_step`
  every action already uses, so a limit on a merged step lands exactly where
  3.2 already proved an action does — checked directly, by comparing a limit
  on the second of two merged drives against the same limit on one drive of
  the combined length: identical `total_ms`.

  Offered only on `drive` / `toPoint` / `toPose`, not `turn`: a limit touches
  *linear* speed only, and a turn moves the robot with angular speed alone —
  offered there, it would look like it did something and silently not.

  **A wording bug in shared library code, found by asking what a kid would
  see, fixed before it shipped rather than after.** The diagnostic for a
  marker landing outside its segment has always said "an action ... was
  dropped", because until now every marker reaching it *was* one. Reading
  that fresh with a speed limit in mind — "an action 200cm into this step was
  dropped" when nothing on screen is called an action — `__report_marker_
  not_in_segment` and the negative-offset path both now say what the marker
  actually is: "a speed limit", "an interrupt", "an action", chosen by
  `isinstance`. Confirmed against the live wheel, not just reasoned about:
  set a limit's end past its step's length in the browser and read back
  *"a speed limit 200.0cm into this step was dropped, because the step only
  goes as far as 75.0cm — try: put it before 75.0cm, or make the step
  longer."* No golden or test pinned the old wording, and the full suite
  stayed green through the change.

  **The chain view (3.4) needed a small addition, not a workaround.** Every
  other marker's chain-text line is a `print()` stand-in, because the desktop
  simulator has no motors to call for real code to reach. A constraint is
  different: `addRelativeDisplacementConstraints(...)` is not simulator-only,
  so the chain carries the *actual* call, unmodified — proved by executing
  the emitted chain through the real `TrajectoryBuilder` and checking its
  `total_ms` against `build_run`'s own, the same anti-drift discipline 3.4
  established. The one complication: `fll_run_template.py` does not import
  `Constraints`/`Constraints2D`, so a chain that uses them now opens with
  `# needs: from pythfinder import Constraints, Constraints2D` rather than
  leaving a pasted `NameError` to explain itself.

  Checked live in the browser: a dramatic limit (5 cm/s across most of a
  75cm drive) took the step from 3.7s to 13.4s and the whole run from 15.7s
  to 25.3s: the ANSWER visibly changes, not just the number in a diagnostic.
  A modest limit (20 cm/s over 10cm) changed `total_ms` by exactly 39ms,
  correctly invisible at the UI's one-decimal-second display — checked in
  Python first so an unchanged-looking screen was known to be right, not
  mistaken for the feature doing nothing.

  17 new tests (`test_speed_limits.py`), including the merged-step and
  chain-execution checks above; 146 pass in total, the one known xfail
  unchanged.
- [ ] ~~**4.6** Hub memory budget: total bytes across all runs in the selector.~~
  *Struck (step 5.7): the hedge above has been confirmed, not just held. A
  DriveBase file costs a few hundred bytes, not the ~15KB a recorded run
  did (step 0.1) -- there is no budget left to watch.*
- [ ] ~~**4.7** *(stretch)* Send straight to the hub over Web Bluetooth, the way
  code.pybricks.com does. Needs the secure context from 2.1.~~
  *Dropped 2026-10-04: not wanted. Download, then upload at
  code.pybricks.com, is the team's flow and works.*
- [ ] ~~**4.8** Sharpen the offline story: check what actually survives a
  competition venue with no route to the host, and whether the service worker
  from 2.9 covers it.~~
  *Dropped 2026-10-04: not wanted. The service worker from 2.9 stays as it
  is; the version stamp beside the title (from the same day) is how to tell
  when a laptop is holding an old copy.*

---

## Phase 5 — drive with Pybricks' DriveBase, not recorded powers

**Why.** The hub file today is a recording: wheel powers and a target heading
every 6 ms, played back against the clock by `trajectory.py`'s follow loop.
Two problems with that, one measured and one structural:

- **Memory.** 6 bytes per state, ~15 KB for `run_a`'s 15.6 s, and every run
  imported by `runs.py` stays on the heap for the whole match — up to ~150 KB
  if the robot drove the full 2.5 minutes. Each run is also one contiguous
  allocation, so fragmentation can fail an import with room to spare overall.
- **No distance feedback.** The follow loop indexes by *time* and corrects only
  *heading*. Nothing checks how far the robot has gone, so battery level, slip
  or a heavier attachment turn directly into overshoot or undershoot, and it
  accumulates along the run.

Pybricks' `DriveBase` runs its motion control in firmware, closes the loop on
the wheel encoders for distance and (with `use_gyro(True)`) on the IMU for
heading, and a run expressed as its calls costs a few dozen bytes per move.

**Why it fits exactly.** Nothing the planner can build today is a curve.
`inSpline` is commented out (`trajectoryBuilder.py:127`), and on a tank drive
`PointSegment` and `PoseSegment` force `tangent = True, linear_head = False`,
so every step is already straight lines and turns in place:

| Step | Built today as | DriveBase equivalent |
|---|---|---|
| `drive` | `inLineCM` | `straight(mm)` |
| `turn` | `turnToDeg` (absolute heading) | `turn_to(deg)` — see 5.6 |
| `toPoint` | turn to face, straight | `turn_to`, `straight` |
| `toPose` | turn to face, straight, turn | `turn_to`, `straight`, `turn_to` |
| `wait` | `wait` | `wait(ms)` |
| `armStep` | `wait` + marker | the arm call itself, with `wait=True` |

**Why dropping timed triggers matters.** With actions placed only by distance,
an action inside a drive is just a split point — no polling loop, no
multitasking, nothing timed on the hub:

```python
db.straight(250, then=Stop.NONE)   # keeps rolling, no slow-down
_action_1(core)                    # starts the arm, returns at once
db.straight(170)
```

The editor already offers only "cm in" for actions and speed limits; `ms`
placement survives only in the run format and `build_run`. **Decided
2026-09-27: timed triggers are removed.**

What this gives up, knowingly: the planner's run time becomes an estimate
(the firmware picks its own acceleration), and an action can no longer fire
partway through a turn.

- [x] **5.1 Prove it on the hub before building anything.** A throwaway
  program in the quick-start repo, not the planner.
  *Done 2026-09-27 as far as the robot allowed — the kids started rebuilding
  the base partway through. The design questions are answered; the
  repeatability comparison and one check move to 5.7's robot session.*
  - A `DriveBase` on the existing drive motors: `axle_track = 160` (from
    `fll_track_width_cm`), `wheel_diameter` **measured** — no measured value
    exists yet in either repo. `use_gyro(True)`.
  - Check the hub's Pybricks firmware has `then=Stop.NONE` on `straight` and
    `turn`. Record the version here.
  - Check that `straight(a, then=Stop.NONE)` followed by `straight(b)` is
    seamless — no visible dip at the join.
  - Check whether `settings()` is accepted mid-motion, between two
    `then=Stop.NONE` moves. Speed limits (5.4) depend on it; if it is refused,
    a limit has to stop the robot at its edges instead.
  - Check what a `turn` is relative to after a drift: the actual heading, or
    the previous target. Decides 5.6.
  - Drive `run_square` both ways — current follow loop, and `DriveBase` —
    five times each, and record where the robot ends up. Once on a full
    battery and once on a tired one.
  - *Done when:* each check above has an answer written here, and the
    end-position spread says whether `DriveBase` is at least as repeatable.
    If it is not, stop and rethink before 5.2.

  The program is `drivebase_test.py` in the quick-start repo: nine tests on
  the run selector's letters, each printing its result on a line starting
  `5.1` so the terminal can be pasted back as-is.

  **Firmware: Pybricks 4.0.1** (`ci-release-101-v4.0.1 on 2026-06-24`).
  Everything phase 5 calls is there: `then=Stop.NONE` on `straight` and
  `turn`, `wait=False`, `use_gyro()`, `done()`, `state()`. The firmware's own
  defaults at a 54.1mm wheel were 188mm/s, 708mm/s², 110°/s, 498°/s².

  **The join is seamless.** A 600mm straight in one call slowed to 180mm/s
  near the 300mm mark; the same distance as `straight(300, then=NONE)` +
  `straight(300)` held 185mm/s there. Splitting a drive at an action costs
  nothing, which is the premise of 5.4's split points.

  **`settings()` works mid-motion.** Accepted between two `then=NONE`
  straights, and it took effect: 97mm/s against 100 asked for. So a speed
  limit is just a `settings` move at its edge, and the robot does not stop.

  **Measured on the old base** — *superseded by the rebuild; kept for the
  record and as a guide to what to expect:*
  - Wheel diameter **54.6mm**, not the nominal 56. The first reading (38 in at
    56) was a mis-measurement; at 54.1 three careful runs went 39½, 39¾ and 40
    in (1003, 1010, 1016mm, mean 1010), so 54.1 × 1.010. The spread, about
    ±6mm per metre, is how repeatable one straight is on that floor.
  - Axle track **165.8mm**, against 160 centre to centre — tyres scrub.
    Two runs at 54.1/162.9 read 359.1° and 354.8° for a 360, i.e. turns repeat
    to about ±0.6%; their mean suggestion, 164.3, scaled by 54.6/54.1.
  - A turn depends on axle track ÷ wheel diameter, so whenever the wheel
    number changes, the axle track has to be scaled with it — the first C run
    was taken at the wrong wheel size and would have given 168.6.

  **What `turn()` is relative to after a nudge: not answered.** The one run
  registered no nudge (89.8° before and after), and with no nudge both
  answers predict ~180°, so the verdict it printed was noise — the program
  now refuses a verdict under 8°. It no longer decides anything: 5.6's
  `turn_to` works from the gyro's actual heading either way (see there).
  Checked in 5.7's robot session instead.

  **Old follow loop against DriveBase: not compared.** One follow-loop square
  ran — 14 899ms against the plan's 14 898, ending 6.3° off in heading — before
  the rebuild. Comparing further is not worth it now: the follow loop's own
  calibration (`fll_real_max_velocity`, the heading PID) belongs to the old
  base as much as the wheel does, and would need re-measuring just to lose.
  The premise is instead checked directly on the new base in 5.7: DriveBase
  squares, five on a full battery and five on a tired one, judged by how
  tightly they group. 5.8 retires nothing until that passes.

  **The built-in team profile keeps its placeholders** (56 / 160) rather than
  taking the old base's numbers, which are now known to be wrong for the
  robot the team will actually drive. The new base gets its own profile from
  B and C.

- [x] **5.2 Remove timed triggers from the run format.**
  - `build_run` rejects `at: {ms}` on an action with a clear diagnostic, and
    speed limits accept only `cm`. The `armStep`'s own implicit marker is
    internal and unaffected (and goes away in 5.4 anyway).
  - Actions on a `turn` fire at its start; any `cm` other than 0 there is a
    warning, pointing at the next step instead. On `toPoint`/`toPose`, `cm`
    is measured along the straight part — which is what the builder's
    displacement markers already do, since turns in place add no displacement.
  - `version` 1 → 2. Before shipping, query Firestore for any saved run with
    an `ms` placement. The editor never wrote one, so expect none; if there
    are, the migration flags them rather than guessing a distance.
  - Update "Run file format" below.
  - *Done when:* tests cover the rejection, the turn rule and the migration,
    and every golden that used `ms` placement is converted or retired
    deliberately.

  **The version bump already happened, in 5.3.** Both steps share the one
  `version: 1 → 2` — 5.3 needed a shape change (a run's `robot` and `start`
  carry more than they used to) before this step existed, so it took the
  bump rather than leave two consecutive ones. `VERSION = 2` and the "Run
  file format" section below are already updated; this step's own remaining
  work (rejecting `at: {ms}`, the `turn` rule, the Firestore query for any
  saved `ms` placement) does not touch `version` again when it lands.

  **`headless.py`: one raw-level check, ahead of everything else.** Every
  action's *raw* `at` — the one a person or an old saved run actually wrote,
  before `_at_within_step` gets to it — is checked for `"ms"` first thing in
  `build_run`'s own loop, and refused with a diagnostic naming the step
  ("give it a distance into the step instead") if it has one. Checking the
  raw value rather than whatever `_at_within_step` computes is what keeps
  the armStep's own implicit marker exempt without a special case: that
  marker is synthesised from `at is None`, never from a raw `"ms"`, so it
  never reaches the check at all. The same raw check runs on a speed limit's
  `from`/`to` in `_add_speed_limit`, which also dropped its now-dead
  temporal branches (`addRelativeTemporalConstraints` and the chain line
  that named it) — only `addRelativeDisplacementConstraints` is reachable
  once `"ms"` is refused up front.

  **A turn's own `cm` action needed real support, not just a rule.** Before
  this step, a cm-based action on a turn silently never fired at all — the
  floating-point sliver 3.2 documented (`19.999997... -> 20.0`) means almost
  no real `cm` value lands inside an `AngularSegment`'s own displacement
  range, `cm: 0` included. `_at_within_step` now recognises `kind == "turn"`
  and routes it through a *temporal* marker instead (`{"ms": into_wait}`,
  always 0 for a turn since `into_wait` resets at the top of the loop for
  anything that is not a wait or an armStep) — the segment's elapsed time is
  reliable where its displacement is not. The `cm` value itself is only
  ever checked for "is this exactly 0", by `_warn_if_turn_action_off_start`,
  which warns rather than drops: "an action on a turn only ever fires at its
  start" / "move it to the next step" — worded to match
  `driveProgram.py`'s own `_process_turn_actions`, which reaches the
  identical rule from the flat move list's own side.

  **`toPoint`/`toPose` needed no code change, only proof.** The plan's own
  claim — cm is measured along the straight part because a composite
  `PointSegment`/`PoseSegment` is one builder segment, and its turn-to-face
  (and, for `toPose`, its final turn) contribute only that same
  floating-point sliver of displacement — turned out to already be true of
  the unmodified builder. Checked by comparing, across four starting
  headings needing nothing up to a full reversal of turning before the same
  40cm leg, `ends_ms - marker_time` for an action at `cm: 10`: identical
  (within 1ms, at the segment boundary) regardless of how much turning
  preceded it, because that remainder sits entirely in the straight part,
  which none of the turning touches. Pinned as
  `test_toPoint_action_is_measured_along_the_straight_part_only`.

  **`driveProgram.py` (5.4) agrees now instead of allowing what `headless.py`
  refuses.** It already rejected `ms` on a moving step; its `_emit_wait` still
  split a `wait` step's own length around a timed action, because a wait's
  length *is* a length of time and, unlike a moving step, "ms" made some
  sense there. But `canCarryActions` in `runEditor.ts` never lets the editor
  attach an action to a `wait` (or an `armStep`) in the first place, so that
  branch served a run neither the editor nor, now, `build_run` can produce —
  one rule in one module, a different one in the other, for a case that was
  never reachable either way. `_emit_wait` is now the one call it always
  was underneath (`moves.wait(ms_len)`); a new `_reject_actions`, called
  alongside the existing `_reject_speed_limits`, refuses any action on a
  wait outright, with a diagnostic naming the step. `armStep` needed no
  equivalent change — its own action was never split by time at all (5.4
  made it one atomic `arm` move), and an explicit `at` of any shape already
  triggered `_emit_arm`'s "anything else attached to it is ignored" warning.

  **Every golden that used `ms` placement, accounted for, none regenerated:**

  - `tests/golden_runs.py`'s own `markers_relative` and `template_run` build
    through `TrajectoryBuilder` chain calls (`.addRelativeTemporalMarker(-1,
    ...)`) — never through a run description — so step 5.2 does not touch
    them at all. They keep proving the *library* still places a temporal
    marker correctly; `tests/golden/markers_relative.txt` and
    `tests/golden/template_run.txt`, and the byte-for-byte hub comparisons
    in `tests/test_hub_module.py` and `tests/test_goldens.py` that are built
    from them, are all untouched and still pass.
  - `tests/test_headless.py`'s own `TEMPLATE_RUN` — a JSON run description,
    not a `TrajectoryBuilder` chain — did use `{"ms": -1}` on its "arm up"
    action, and did drive its own byte-for-byte comparison against
    `tests/golden/hub/template_run.py`. Converted to `{"cm": -1}`, the same
    "1 before the end" idiom in distance instead of time. That moves the
    marker from 7942ms to 7673ms, so the comparison could no longer be
    byte-for-byte on `MARKERS` — split into `motion_only()` (STEPS/COUNT/DATA,
    still byte-identical, since where a marker sits changes nothing about the
    motion) plus explicit marker-order assertions, with the reasoning
    written into both the test and `TEMPLATE_RUN`'s own comment. The
    byte-for-byte `MARKERS` proof against that same golden file is untouched,
    at the library level, in `test_hub_module.py`.
  - `tests/test_python_view.py`'s copy of the template run, and
    `tests/test_drive_program.py`'s, both had their own `{"ms": -1}`.
    The python-view copy converted to `{"cm": -1}` like `TEMPLATE_RUN` did.
    The drive-program copy stayed `{"ms": -1}` on purpose — that test's whole
    point was the *gap* between `build_run` still accepting it and this
    module already refusing it, and closing that gap is what this step is
    for. Renamed and rewritten to assert the closed state: both now refuse
    it, naming the same step, with the geometry and the one placeable action
    (`arm_down`) still agreeing between them.
  - `tests/test_action_boundaries.py`'s `test_an_action_at_zero_milliseconds_
    fires` pinned a boundary (`ms: 0` fires, like `cm: 0`) that no longer
    exists to pin — rewritten as `test_an_action_placed_by_time_is_refused_
    not_dropped`, asserting the refusal instead, with a docstring explaining
    why "refused" is the more honest failure than the silent "dropped" this
    module already guards against.
  - `tests/test_speed_limits.py`'s `test_mismatched_units_is_an_error` (one
    end `cm`, the other `ms`) is no longer about a *mismatch* — `ms` is
    refused outright now, matched or not — renamed to
    `test_a_time_based_limit_is_refused`, plus a new
    `test_a_purely_temporal_limit_is_also_refused` for the case where both
    ends agree on `ms`, which used to be accepted.

  **Nine new tests beyond those conversions**, in `test_headless.py`: `ms`
  refused on each of drive/turn/toPoint/toPose with the same diagnostic
  shape; an old, hand-shaped `version: 1` run with an `ms` action still
  builds and flags only that one step (the migration path, run against a
  literal old-saved-run shape rather than inferred); a turn action at `cm: 0`
  firing clean; a turn action off 0 firing with the warning; a speed limit
  refused for `ms`; and the toPoint/toPose pin above.

  **Web:** `RunAction.at` and `SpeedLimit.from`/`to` in `web/src/types.ts`
  dropped their `ms?: number` field — cm-only now, matching what the editor
  already wrote and what `build_run` now accepts. `cd web && npx tsc
  --noEmit` passed with no changes needed anywhere else: nothing in
  `runEditor.ts`, `main.ts` or `store.ts` ever read `.ms` off an action or a
  limit. Checked, not just assumed, that an old saved run with `ms`
  placement still **loads**: `store.ts`'s `looksLikeRun` only checks
  `name`/`start`/`steps` at the top level, never an individual action's
  shape, so nothing about a tightened type stops a v1 file with `{"ms":
  ...}` on disk from parsing and rendering — JSON has no idea what the
  TypeScript type says. The action's number box shows "0 cm in" for it
  (the existing `action.at?.cm ?? 0` fallback, unchanged), and the
  diagnostic `build_run` now returns lands on the right step through the
  same generic `problem.step === index` filter every other diagnostic
  already uses — nothing keyed to actions specifically. Not opened in an
  actual browser — no way to drive Chrome from this session — so this is
  read from the code, the way 5.3 already flagged its own UI work; worth a
  glance at a v1 file loaded for real before relying on it.

  **Firestore survey, read-only.** `web/src/firebase.ts`'s project id
  (`pythfinder-planner`) and API key are not secrets — the comment on them
  says so, and `firestore.rules` opens every collection to anonymous reads —
  so a plain `POST .../documents:runQuery` against the same collection-group
  shape the mentor view already uses (`{"structuredQuery": {"from":
  [{"collectionId": "items", "allDescendants": true}]}}`) needed no
  credentials. **Two saved runs exist**, `Lyla/run_a` and `paul/run_a`
  (owner/name only — contents were not pasted anywhere, per the instruction
  to report counts and names alone). **Neither has `ms` placement** on any
  action or speed limit — checked by walking every `mapValue` in each run
  for one whose only keys are `cm`/`ms` and includes `ms`, which would catch
  an action's `at`, a limit's `from`/`to`, or a hand-edited example of
  either. Matches the plan's own expectation (the editor never wrote one).
  No write, update or delete call was made against the project.

  **Verified:** `uv run python -m pytest tests -q` — **227 passed, 3
  skipped, 1 xfailed**, against 218 passed / 3 skipped / 1 xfailed before
  this step. The skips and the xfail are unchanged, both from 5.4. +9 passed
  nets out the nine new tests above in `test_headless.py`, minus one
  (`test_drive_program.py`'s three wait-splitting tests replaced by two
  refusal tests), plus one (`test_speed_limits.py`'s one mismatch test
  replaced by two refusal tests) — every other change above renamed or
  edited an existing test in place rather than adding or removing one.
  `cd web && npx tsc --noEmit` passes clean.

  **Left for later steps, as the plan already knew.** The run-time estimate
  is still built from the old recorded trajectory, and stays that way until
  5.5 generates the hub file from the DriveBase move list; this step only
  changes what a run description is allowed to *say*, not yet how it is
  compiled for the hub.

- [x] **5.3 Robot profiles and start positions: several of each, selectable,
  and addable from the page.** Replaces 4.2 and 4.3. Needed before 5.5,
  because the generated file has to carry the DriveBase numbers from
  somewhere, and there is more than one set of them (a practice robot and a
  competition robot, a rebuild mid-season). Likewise more than one start —
  left and right launch areas, and whatever a mission needs.
  - **A robot profile** is a name plus two groups of numbers:
    - *planning* — what `RobotNumbers` already carries and
      `robot_from_description` already reads: track width, top speed, centre
      offset, width, length.
    - *DriveBase* — `wheel_diameter_mm`, `axle_track_mm` (starts as the track
      width, but kept separate because Pybricks' axle track is often tuned on
      the robot to make turns land), `straight_speed`,
      `straight_acceleration`, `turn_rate`, `turn_acceleration`, `use_gyro`.
      Units as Pybricks takes them, so the numbers go into the file
      unconverted.
  - **A start position** is a name plus `x`, `y`, `head` — the numbers the
    run's `start` already holds.
  - **Choosing them.** Two pickers in the run's header, "Robot" and "Start".
    Picking a start puts the robot there (the old 4.3's snapping). Dragging
    the robot off it makes the start "custom", still with the name it came
    from. Each picker ends with "＋ New…", and the selected entry has "Edit".
  - **Adding them.** A small inline form under the picker, not a dialog —
    fields with their units, Save and Cancel. "New start" is pre-filled from
    wherever the robot currently sits on the field, so the usual way to add
    one is to drag the robot into place and save it. "New robot" is
    pre-filled from the selected robot, so a variant is one change away.
  - **Stored team-wide**, in Firestore as `robots/<name>` and
    `starts/<name>` (not per-owner like runs — the team shares one robot),
    with the same open rules as runs and a cached copy in browser storage, so
    the pickers still work offline. The team robot and the left launch pose
    (-46, -83, 0) are built into the page, always present and not deletable,
    so an empty or unreachable store never leaves nothing to pick.
  - **A run keeps its own copy**, not a reference: `robot` becomes the
    profile's name *and* its numbers, and `start` gains the name it came
    from. A run already travels as a `.json` file (see `store.ts`), and has
    to mean the same thing on a laptop that has never seen that profile. If
    the named profile has since changed, the run says so next to the picker,
    with a one-click "use the current numbers". Editing a profile never
    silently changes a run that was already driving correctly.
  - **On the hub**, the generated `run()` starts by handing the profile's
    numbers to `core` (5.6), which rebuilds its DriveBase only if the
    geometry differs and then applies the speeds. So `robot.py` holds no
    tuning of its own, and the planner is the one place those numbers live.
  - Folds into 5.2's format change: one `version` bump, not two. An old run's
    `"robot": "fll_team"` loads as the built-in team profile.
  - *Done when:* a profile and a start added on one laptop appear in the
    pickers on another, a run saved with them opens the same on a third that
    is offline, and editing a profile shows the "changed since" note on a run
    that used it rather than altering it.

  **Built as specified, with one thing the plan left for whoever built it to
  settle.** `web/src/profiles.ts` holds the two built-ins (`TEAM_ROBOT` from
  `robotConfig.py`'s own numbers, `wheel_diameter_mm: 56` marked as an
  unmeasured placeholder and `axle_track_mm: 160` from the 16cm track width;
  `LEFT_LAUNCH_START` at `(-46, -83, 0)`), the Firestore reads/writes
  (`robots/<name>`, `starts/<name>`) and the browser-storage cache, all in
  `store.ts`'s own best-effort style — every remote call returns cleanly
  offline, and both built-ins stay in the list even then. `firestore.rules`
  opens both collections the same way runs already are.
  `web/src/profilePicker.ts` is one generic widget (a `<select>` ending in
  "＋ New…", an "Edit" button, and an inline form of labelled fields — never
  a dialog) driving both pickers in `main.ts`'s run header, told what to edit
  through get/set closures rather than knowing about robots or starts itself.

  **What the plan left open: telling "dragged away" apart from "someone
  edited it".** A run's `start` keeps its `name` through a drag, per the
  plan — but that means a dragged start and a start whose shared numbers
  changed elsewhere look identical: both are "this run's copy of `<name>`
  no longer matches the live `<name>`". Distinguishing them would need a
  second, separately-tracked flag with no use beyond cosmetics, since the
  fix is the same either way: copy the current numbers in. So both pickers
  treat the two cases as one — a note reading `differs from the current
  "<name>"` with a single "use the current numbers" button — for robots and
  starts alike. This satisfies the plan's "custom" and "changed since"
  language as one mechanism rather than two.

  **Verified in Node against `pythfinder.headless`, not yet in a browser.**
  `robot_from_description` now reads `description.get("planning",
  description)`, so a named profile's nested numbers, a bare `RobotNumbers`
  object and `"fll_team"` all resolve to the same `RobotConfig` —
  `tests/test_robot_profiles.py` checks the four attributes that matter
  (`track_width`, `REAL_MAX_VEL`, `WIDTH_CM`, `LENGTH_CM`) agree across all
  three, that a profile's `driveBase` numbers change nothing about the
  planned run even when set far from the built-in's, and that
  `"fll_team"` still resolves via `robot_from_description` and reports
  `version: 2` from `build_run`. `cd web && npx tsc --noEmit` passes.
  `python -m pytest tests -q` (via `uv run`): **152 passed, 1 xfailed** — the
  147 from before this step plus these 5, the one known xfail unchanged.
  **Not opened in an actual browser** — no way to drive Chrome from this
  session — so the picker UI, the inline forms, the drag-vs-edit note, and
  the offline fallback are checked by reading the code and by the type
  checker, not by watching them run. Worth a real look before relying on it
  at a practice.

  **Left for later steps, as the plan says.** No hub-side `core.configure`
  and no DriveBase numbers in the generated file (5.5/5.6); the download
  format is untouched. No delete for a profile or a start — the plan only
  ever asks for "＋ New…" and "Edit", and built-ins cannot be removed anyway,
  so there was nothing pushing towards adding one.

- [x] **5.4 Compile a run into a move list (headless, on the PC).** A new
  `pythfinder/Export/driveProgram.py`, taking the same run description as
  `build_run`.
  - Walk the steps tracking the planned pose, and emit a flat list:
    `straight(mm, then)`, `turn_to(deg)`, `wait(ms)`, `action(n)`,
    `arm(step)`, `settings(speed)`. All the geometry — `toPoint`'s facing
    angle and distance, `reversed` as a negative distance and +180° — is done
    here, so the hub only gets numbers.
  - Split drives at every action and speed-limit edge. Moves that flow into
    another move get `then=Stop.NONE`; the last move before a wait, an arm
    step or the end of the run stops.
  - Negative `cm` ("from the end") resolves here, against the step's own
    length, as `_at_within_step` does now.
  - *Done when:* for every golden run, the end pose implied by the move list
    matches `build_run`'s end pose to within 1 mm and 0.1°, and action order
    matches the order `build_run` fires them.

  **`compile_drive_program(run)` returns `{ok, moves, diagnostics, end_pose}`,
  not a bare list.** `build_run`'s own diagnostics-as-data shape (step 1.6)
  fit exactly: an action a child placed in time on a moving step is an
  ordinary planning mistake, not something to raise an exception for, and
  `end_pose` is free to return and is exactly what a test needs to check
  against `build_run`'s own. `moves` is the flat list the plan asked for,
  plain dicts, one of `straight`/`turn_to`/`wait`/`action`/`arm`/`settings`.
  An `action` move carries its own `do` and `label`, not just an `id` — unlike
  a `build_run` marker, which leaves the hub file to look the rest up
  afterwards, this list is everything step 5.5 needs with no second walk over
  the original run.

  **No `RobotConfig`, no `TrajectoryBuilder`, no acceleration profile.**
  Unlike `build_run`, this module never has to know how fast the robot can
  go, only where it ends up — the whole point of handing motion to the
  DriveBase. Pose is tracked with plain trigonometry, matching the library's
  own formulas line for line: `inLineCM`'s `pose + cm·(cos, sin)(head)` for a
  drive, `pointSegment.py`'s `atan2(dy, dx)` tangent (±180° if reversed) for
  `toPoint`/`toPose`'s facing turn, and `turnToDeg`'s target heading. Every
  `turn_to` move carries that target as `deg` — and also, as `by`, the signed
  rotation the library itself plans to make: `find_shortest_path` normally,
  `find_longest_path` when a `turn` step's own `reversed` asks for it
  (angularSegment.py). Picking *which way* to spin, and turning by more than
  `by` says, is still 5.6's job; `by` only records what was planned, not how
  the hub carries it out. (An earlier version of this step left `by` out
  entirely, reasoning that both paths reach the same `deg` — true, and
  irrelevant: see the correction below.)

  **`then` is decided by one rule, not two.** A straight gets `then: "none"`
  whenever it flows directly out of the straight before it — same heading,
  same direction of travel — whether that boundary came from splitting at an
  action/speed-limit edge inside one step, or from two separate `drive` steps
  of the same sign back to back with nothing between them: both are "one
  straight flowing into another", checked the same way. An action or a
  `settings` change in between does not break that continuity; a real turn, a
  wait or an arm call does. A turn that gets *skipped* for changing nothing
  (see below) is not a real turn, so it does not break continuity either —
  two drives either side of a no-op turn merge exactly as if the turn had
  never been written.

  **A turn that changes nothing is skipped — decided by `by`, not by
  comparing headings.** `find_longest_path` (the library's own "spin the long
  way round") still lands on the same absolute heading as `find_shortest_path`
  would, but by a very different physical sweep — 90° one way is a different
  arc of the mat than 270° the other way, even facing the same direction at
  the end. A turn is skipped only when `abs(by) <= HEADING_EPSILON_DEG`, which
  also correctly catches a case comparing headings alone would miss:
  `turnToDeg(0, reversed = True)` from a heading of 0 is not a no-op, it is a
  full 360° loop (`find_longest_path(0, 0) == -360`, since `signum(0)` reads
  positive) — real, visible motion that a "does `deg` equal the current
  heading?" check would have silently dropped. Where a turn genuinely is
  skipped, it does not break a straight run either side of it: two drives
  around a no-op turn still merge into one continuous roll.

  **Found and fixed after this step first shipped: `reversed` was being
  thrown away.** The first version of this step reasoned that since
  `find_longest_path` and `find_shortest_path` reach the same final heading
  (true — proven by construction: `head + by ≡ target (mod 360)` either way),
  a `turn_to` move only ever needed to carry that target, and wrote a test —
  `turnToDeg(137)` and `turnToDeg(137, reversed = True)` produce
  byte-identical move lists — that asserted the bug as if it were a feature.
  The reasoning mistook "reaches the same place" for "gets there the same
  way": a robot told to turn 90° clockwise and one told to turn 270°
  counter-clockwise end up facing the same way, but sweep entirely different
  arcs of the mat on the way there, which matters on a table with things on
  it. Caught in review, not by a test — the test that would have caught it
  had to be written *after* the mistake was named, which is itself the
  lesson: a test that only checks the property you already believe cannot
  catch a wrong belief. `by` now rides along on every `turn_to`, `turn`'s
  `reversed` feeds `find_longest_path` instead of being discarded, and the
  reversed-back-to-the-same-heading case above is covered directly. Two new
  tests pin the fix: a reversed turn's `by` has `abs(by) > 180` and the
  opposite sign from the unreversed one, and — across every comparable golden
  run — summing every `by` from the start heading lands exactly on the
  reported end heading, mod 360, which is what makes `by` trustworthy for
  5.6 to replay rather than merely plausible.

  **Timed placement is trivial inside a `wait`, and refused on a moving
  step, exactly as the plan asked.** A `wait` step's own length splits around
  every action on it — `wait(a)`, `action`, `wait(b)`, for however many
  actions fall inside it. A `drive`/`turn`/`toPoint`/`toPose` step with an
  action or speed limit placed in *time* gets a clear error diagnostic naming
  the step instead: step 5.2 removes time placement from the format
  entirely, it just has not landed yet, so an old saved run can still
  describe one, and the honest answer is "not supported" rather than a
  guessed distance.

  **`armStep` simplifies to one atomic `arm` move, not a wait-then-marker.**
  The old recorded format needed a wait segment sized by `angle/speed` plus
  an implicit marker at the moment the robot came to rest, because a marker
  was the only way to fire code partway through a trajectory. A move list has
  no such restriction — the arm step *is* the call, blocking (`wait: True`)
  for as long as the motor takes — so the wait segment, the estimate that
  sized it, and the marker are all gone. Step 5.2's own note on this ("the
  armStep's own implicit marker is internal ... and goes away in 5.4 anyway")
  said as much before this step existed. An explicit `do` on the armStep's
  one action, where earlier steps allowed it, still overrides the step's own
  motor call — kept for whoever relies on it, but more than one action, or
  one with its own `at`, cannot be placed against a single blocking call and
  is reported rather than guessed at.

  **The normal speed a `settings` restore uses reads the robot's own
  `driveBase.straight_speed` (step 5.3's shape) when there is one, and falls
  back to 200mm/s — the placeholder `TEAM_ROBOT.driveBase.straight_speed` in
  `web/src/profiles.ts` — for `"fll_team"`, the pre-5.3 bare-numbers shape, or
  a profile saved before 5.3 added `driveBase` at all.** None of those carry
  a number to read, and 200 is the same placeholder the browser already
  shows, so a run built from one is not quietly assigned a different speed
  than the page displays.

  *Verified:* `uv run python -m pytest tests -q` — **218 passed, 3 skipped, 1
  xfailed** (152 passed + 1 xfailed before this step; 3 skips are golden runs
  with no run-description equivalent at all — `markers_absolute`,
  `constraints_marker`, `interrupt_marker` — each built straight against
  `TrajectoryBuilder` calls the JSON format never exposes, recorded with a
  reason rather than left out). Every golden run that *does* have a
  run-description shape (`line_forward/backward/merged`, `wait_merged`,
  `turn_ccw/cw/reversed`, `to_point[_reversed]`, `to_pose[_reversed]`) has its
  end pose checked against `build_run`'s own, well inside 1mm/0.1° — the
  worst observed difference was 0.0006° on a `toPoint` leg, from rounding a
  turn to 4 decimal places on the way out. `template_run` (the run the team
  actually drives) and a cm-only cut of `markers_relative` are checked too:
  the template run's real "arm up" action uses `{"ms": -1}` on a `drive`
  step, which this module correctly refuses — the test asserts the refusal
  names the right step *and* that the end pose still matches despite it,
  since a rejected marker does not touch the geometry.

  **One thing the plan did not settle, decided here:** whether an action
  move should carry only `id` (the plan's own example) or also `do`/`label`.
  Went with carrying both, so step 5.5 does not need a second pass over the
  original run to look up what an action does — the same reasoning
  `build_run`'s own `firing_order` already uses for markers, applied one step
  earlier.

- [x] **5.5 Generate the hub file from the move list.** Same shape as step
  3.1's file — actions as functions, one `run(core)` — so `runs.py` does not
  change. Reuses `_actions_source`'s action rendering; `run()` becomes the
  move list as calls. No `STEPS`/`MARKERS`/`COUNT`/`DATA`, and no `from
  trajectory import Trajectory`.
  - *Done when:* generated files compile under MicroPython's grammar (the
    existing code-action checks), and a snapshot test pins the text for the
    template run.

  `pythfinder/Export/driveModule.py`: `drive_module_text(run)` returns
  `{ok, module_text, diagnostics}`, `build_run`'s shape, with no file at all
  when the move list has an error. The action functions come from
  `hubModule.action_functions`, split out of `_actions_source` so both
  formats write them in one place (the recorded format's tests are
  unchanged by the split). The template run comes out as:

  ```python
  def run(core):
      """Drive this run. The only thing runs.py needs to call."""
      drive = core.configure()
      core.set_heading(0)

      drive.straight(350, then=Stop.NONE)
      _action_1(core)        # arm down
      drive.straight(400)
      wait(600)
      core.turn_to(90, 90)
      drive.straight(290, then=Stop.NONE)
      _action_2(core)        # arm up
      drive.straight(10)
      core.turn_to(201.8, 111.8)
      drive.straight(807.8)
      core.turn_to(0, 158.2)

      core.stopTaskMotors()
  ```

  **The whole file is 1 KB, against 15.6 KB of `DATA` alone** for the same
  run recorded (step 0.1) — and every line of it is readable.

  **This fixes what 5.6 has to provide on `core`** — four things, and
  nothing else:
  - `core.configure(wheel_diameter, axle_track, straight_speed,
    straight_acceleration, turn_rate, turn_acceleration, use_gyro)` → the
    DriveBase. A run with a 5.3 profile passes its numbers, two to a line; a
    run without one (`"fll_team"`, bare numbers) calls `configure()` with
    none, gets `robot.py`'s defaults, and a warning says so rather than
    inventing numbers nobody measured.
  - `core.set_heading(deg)` — the run's start heading. `turn_to` works in
    absolute field headings, so the gyro has to agree with the plan about
    which way the robot faces before the first move. (The recorded format
    got away without this only because every run so far started at 0.)
  - `core.turn_to(deg, by)` — see 5.6.
  - `core.stopTaskMotors()` at the end, as the follow loop always did, so an
    attachment a parallel action started does not run on into the next run.

  An arm step is inline in `run()` under its label, guarded like a motor
  action (`if core.rightTask is not None:`) and blocking (`wait=True`); a
  code override is the team's own and unguarded, as in 3.3. Imports appear
  only when used: `Stop` for a `then=Stop.NONE`, `wait` for a wait.

  *Verified:* `uv run python -m pytest tests -q` — **242 passed, 3 skipped, 1
  xfailed** (227 before; 15 new in `tests/test_drive_module.py`). Every
  generated file in them goes through `compile()`, the same parse check step
  3.3 uses for code actions — not a MicroPython compiler, which would need
  `mpy-cross` installed; nothing emitted is outside the subset
  `trajectory.py` already runs on the hub. The template run is pinned whole
  in `tests/golden/drive/template_run.py`. Not yet reachable from the
  planner: the Download button still writes the recorded file until 5.7.

- [x] **5.6 Hub side (quick-start repo).** *Done 2026-10-04 — a regenerated
  `run_a` drives from `runs.py`; see 5.7's robot session.*
  - `robot.py` builds `core.drive_base` from the 5.1 numbers as a default,
    and `core.configure(...)` takes a profile's numbers from a generated
    `run()` (5.3): a new DriveBase only if wheel diameter or axle track
    changed, then `settings()` and `use_gyro()`.
  - A `turn_to(core, deg, by)` helper, working from the IMU's *actual*
    heading so a drift gets corrected at every turn instead of carried
    forward. Of all the rotations that land on `deg` from where the robot
    really is — `wrap(deg - heading) + 360k` — it takes the one closest to
    the planned `by`. That is the shortest way when the plan was, the long
    way when a `reversed` turn planned one, and a small correction on top
    either way. Correct whatever `turn()` is relative to, which is why 5.1's
    unanswered nudge test no longer decides anything here.
  - **Note (from 5.4): a `turn_to` move's `by` is not a suggestion.** Where
    `abs(by) > 180`, or its sign disagrees with the shortest path from the
    hub's own current heading, this helper's "always shortest" default is
    the *wrong* answer — the run was planned to sweep the long way round (a
    `turn` step's `reversed`), and correcting toward the shortest path would
    silently drive a different arc of the mat than the one the run was
    checked against. `by`'s own direction and magnitude have to win whenever
    they disagree with "shortest from here".
  - `trajectory.py` stays until every run on the hub has been regenerated;
    old and new files can sit in the same `runs.py`.
  - *Done when:* one regenerated run drives from `runs.py` via the selector.

  **Written 2026-09-27 in the quick-start repo** (committed there as
  `61c9e3f`, with the rebuilt base's `config.py` in `1f85bad`).
  - `config.py` gains `WHEEL_DIAMETER_MM` and `AXLE_TRACK_MM` — the old
    base's 54.6 and 165.8 from 5.1 for now, marked for re-measuring on the
    rebuilt base. They are only the fallback for a run with no profile.
  - `robot.py` builds `core.drive_base` from them at start-up, gyro on, and
    adds the three things 5.5's file calls: `configure(...)` (a new DriveBase
    only if the wheel or axle track changed; any speed left out goes back to
    the firmware's default, so one run's settings never leak into the next),
    `set_heading(deg)`, and `turn_to(deg, by)` — of the rotations that end
    facing `deg` from the gyro's actual heading, the one closest to `by`.
  - `drivebase_test.py` now reads those numbers from `config.py` and uses
    `core.configure()` rather than making a second DriveBase of its own.

  *Checked on the laptop, with Pybricks stubbed:* the template run's
  snapshot file (5.5) imported against the real `robot.py` replays its moves
  in order and ends facing 0; `turn_to` from a 5° drift turns 85 for a
  planned 90 and −275 for a planned −270; `turn_to(0, −360)` keeps the full
  loop; a heading counted past 360 by the gyro makes no difference; a
  profile with different geometry makes a new DriveBase, and a later run
  without one goes back to `config.py`'s.

  **Open until the hub says:** whether Pybricks allows a new DriveBase on
  motors an earlier one already used. `configure()` relies on that whenever a
  run's profile differs from `config.py` — and today it always will, since
  the planner's built-in profile still holds the 56 / 160 placeholders.
  (That one DriveBase and the follow loop's `dc()` calls can share the motors
  *is* shown: 5.1's test G.) Added to 5.7's robot session.

- [x] **5.7 Planner UI.**
  - Download writes the new file. The Python view (3.4) no longer needs to
    elide anything — the whole file is readable.
  - The download readout says moves and bytes, not states. Step 4.6 (hub
    memory budget) becomes unnecessary; strike it.
  - The playback and run time are labelled as an estimate.
  - *Done when:* verified in the browser, and "Done on the robot" as in 2.7.
  - **The robot session left over from 5.1**, on the rebuilt base, with
    `drivebase_test.py`: B three times and C twice, for the new base's
    profile (scale the axle track with the wheel, as 5.1 found); F with a
    real twist; and the DriveBase square (H or I) five times on a full
    battery and five on a tired one. The groups have to be tight — that is
    the premise of the whole phase, and 5.8 waits on it.
  - In the same session, for 5.6: download one run from the planner, add it
    to `runs.py`, and drive it from the selector — once with a profile whose
    wheel and axle numbers match `config.py`, once with numbers that differ,
    which is what shows whether a second DriveBase on the same motors works.
  - *Progress, 2026-09-27, rebuilt base* (wheels now on F and B, no colour
    sensors): B three times at 54.6 went 40¼, 40, 40 in (mean 1018mm), so
    the wheel is **55.6mm**; C at 55.6/168.8 turned 379.6°, giving **160.1mm**,
    and a second C at 160.1 read 360.2° — settled. The new base is 8.7mm
    narrower in effective track than the old one, far more than scaling for
    the wheel alone would have guessed. Both numbers are in `config.py` and
    the planner's built-in team profile, deliberately equal. F, with a real
    nudge this time: turned to 90.1, pushed to 127.2, and a further
    `turn(90)` ended at 216.7 — 127.2 + 89.5. **`turn()` counts from the
    actual heading**, so a drift would be carried into every later turn; 5.6's
    `turn_to`, working from the gyro each time, is what stops that.
  - *Done 2026-10-04:* the DriveBase square (I) **looked good** to the team
    — judged by eye, not the measured five-and-five the plan asked for. And
    `run_a` drove from `runs.py` on the robot, and **worked great**.

    That `run_a` was not one of the saved runs — both saved `run_a`s in
    Firestore are the 15.6s template, and the hub's was 23.1s. Its steps
    were recovered from the recording itself (drive 75, wait 600, turn to
    90, drive 30, go to pose (-51.2, -83, 0), turn to 90, drive 30, turn to
    0, drive 30); rebuilt with `build_run`, that reproduces the old `DATA`
    byte for byte, so it is the same run. It was generated with
    `drive_module_text` directly rather than through the Download button —
    the same function the button calls since 5.7 — with the measured team
    profile: 0.6KB in place of 23KB. `runs.py` imports it as `planned_a`,
    since `import run_a` beside `def run_a()` lets the function replace the
    module, and a DriveBase file has no `DATA` for `Trajectory()` to read.

    **A second DriveBase on the same motors: refused.** Tested the same day
    (`drivebase_test.py`, test J): `OSError(16, 'Device or resource busy')`.
    A motor belongs to one DriveBase for the whole program, so 5.6's
    `configure()` could never change the wheel or axle track — any run whose
    profile disagreed with `config.py` would have crashed on its first line.

    It never needed to. A run's distances are real millimetres on the field;
    what makes the robot drive them right is *this robot's* measured wheel
    and track, which live in `config.py`. So `configure()` now keeps those,
    applies the run's speeds as before, and prints a warning naming both
    sets of numbers when the run's copy disagrees by more than 0.1mm
    (quick-start `852726c`). Test J, rewritten for that and run on the hub
    the same day: the warning printed, the same DriveBase was kept, and it
    drove 100mm out and back without error. **Which means a profile's `wheel_diameter_mm`
    and `axle_track_mm` no longer steer the hub at all** — they are a record
    of what the run was planned for, and the warning is the only thing that
    reads them. **Decided 2026-10-04: kept, as that check**, and the robot
    form says so under them: "these two must match the robot's config.py —
    only used to warn" (`78e726f`).

  **The planner-UI half is done; the robot session above is still
  outstanding** — that is what keeps this box unticked.

  - `build_run` (headless.py) now calls `drive_module_text` itself and hands
    its file back as its own `module_text`, rather than the recorded
    rendering (`hubModule.py`) it used to build. **Wired inside `build_run`,
    not alongside it in the worker,** because the worker's protocol is one
    Python call per build (2.2) — a second call from `worker.ts` would mean
    either a second round trip or reaching into Pyodide's globals from the
    JS side, and would still need somewhere to merge the two diagnostics
    lists. Doing it in `build_run` keeps that one-call contract, and keeps
    the merge in Python next to the diagnostics it is merging.
  - `code_text` (3.4's elided view) is gone from the contract, not just
    unused: the DriveBase file has no payload to elide, so `module_text` and
    what used to be `code_text` would always be identical. The Python view
    (`main.ts`) now reads `module_text` for both the download and the
    read-only box, and the panel's own wording dropped "the code half of the
    file above" for "the whole file above" — 3.4's *other* view, the
    equivalent `TrajectoryBuilder` chain (`builder_source`), is untouched:
    it was never built from the recorded format and step 5.5 didn't change
    it.
  - **Diagnostics from `drive_module_text` reach the same `diagnostics`
    list `build_run` already returns, not a second list** — but not by
    concatenating the two wholesale. `compile_drive_program` (5.4) enforces
    the same placement rules `build_run`'s own loop does (5.2 unified them
    on purpose), so when a run is broken, both usually flag *something* —
    in different words, and, for a step two merged drives share, quite
    possibly against a different step number (`compile_drive_program` checks
    each described step's own length; it does not know which steps
    `TrajectoryBuilder` merged into one acceleration profile). Showing both
    would tell a team member the same mistake twice. So: a run-wide
    diagnostic (`step: None` — today, only "this run has no DriveBase
    numbers of its own") always gets through; a step-specific one from the
    drive compiler is folded in only when `build_run`'s own loop found
    *nothing* to say about that step, i.e. only when it is genuinely new
    information. The one case this could still miss — the drive compiler
    alone refusing a shape `build_run`'s own loop missed entirely — is
    covered too: when that happens, every one of its diagnostics is kept.
  - `hubModule.py`, `Trajectory.hub_module`/`hub_module_code`, and the hub's
    own `trajectory.py` are untouched. `build_run`'s private wiring to them
    (`_hub_module`, `_hub_module_code`, `_label_for`, and the `action_code`
    map that fed them) is deleted, since nothing calls it now — the
    functions themselves, and their own tests (`test_hub_module.py`), are
    what step 5.8 will decide about, not this step.
  - The readout (`download.ts`'s `hubCost`) now counts **moves**, read out
    of the generated file's own text the same way the old "states" count
    was (`COUNT = ...`): there is no structured move list on the browser
    side of the worker boundary, only the text. It matches lines that
    drive, turn, wait, change settings, or fire an action —
    `drive.straight(`, `core.turn_to(`, a `wait(` with a number after it,
    `drive.settings(`, `_action_N(core)`, and any `core.*Task.*(` call (an
    arm step's own inline call). Bytes are the file's real UTF-8 size
    (`TextEncoder`), not a computed payload size — there is no fixed-size
    payload left to compute. The template run's default file now reads
    **"7 moves, 0.6KB on the hub"**, replacing "2607 states, 15.3KB".
  - The clock (`total`) and the run readout both gained a leading `~` and a
    hover title — *"an estimate — the firmware picks its own
    acceleration now"* — and the run readout's own label reads
    "run (estimate):". Matches the "(estimated)" wording step 4.5's own
    chain output already uses for an arm step's line.
  - Struck 4.6 in the doc, with the reason: its own "likely unnecessary"
    hedge is now confirmed, and the risk-list entry above that pointed at it
    is updated to say so.
  - **Deviation from the brief.** The brief asked for "any drive_module_text
    diagnostics ... on the right step or as run-level" — read literally,
    every one of them, always. What is actually built is narrower, for the
    duplicate-message reason just above: a step-specific one only gets
    through when `build_run`'s own loop had nothing to say about that step.
    The one the brief names by example — "no DriveBase numbers of its own"
    — is exactly the case that always gets through (it is always run-wide),
    so the example still holds; it is the general, step-specific case that
    does not, on purpose.

  **Python tests.** `uv run python -m pytest tests -q` — **242 passed, 3
  skipped, 1 xfailed, unchanged in total** (same before and after: two tests
  that pinned the recorded format's elision through `build_run`
  (`test_python_view.py`) were replaced by one that pins the opposite — that
  `module_text` elides nothing now — and the elision itself moved to a new
  test in `test_hub_module.py`, called directly against
  `Trajectory.hub_module_code` so that coverage does not just move house,
  it moves onto firmer ground: the exact function 3.4 always meant). Every
  test across `test_action_boundaries.py`, `test_code_actions.py`,
  `test_editor_shapes.py`, `test_headless.py`, `test_robot_profiles.py` and
  `test_speed_limits.py` that read `module_text`/`code_text` expecting the
  recorded format's own shape (`from trajectory import Trajectory`, a
  trailing comma on a bound `lambda`, `MARKERS = (...)`, a `COUNT =` line)
  was updated to check the DriveBase file's own shape instead, each with a
  comment saying why — not deleted, since the recorded format's own tests
  (`test_hub_module.py`, `test_drive_module.py`, `test_drive_program.py`)
  were never routed through `build_run` and keep passing unchanged.

  **Verified in the browser** (`npm run dev` still cannot start Pyodide —
  pre-existing, step 2's own note; built the wheel, slimmed it, `npm run
  build`, served the `dist/` with `vite preview`): Pyodide started in
  Chrome, `build_run` returned no console errors, and for the autosaved
  template run (five steps, the "Team robot" profile, which carries its
  own DriveBase numbers): the field, steps and 1 problem (the table
  overhang) drew as before; the readout read **"7 moves, 0.6KB on the
  hub"**; the clock read **"0.0s / ~15.6s"** and the run line read
  **"run (estimate): ~15.6s, 1 problem"**; **Download .py** was enabled;
  and opening the Python panel showed the whole generated file — docstring,
  `core.configure(...)` with the profile's own numbers, every
  `drive.straight`/`core.turn_to`/`wait` call, `core.stopTaskMotors()` —
  with no `DATA`, no elision, and the panel's own text reading "the whole
  file above". **Not checked in the browser:** the "no DriveBase numbers of
  its own" warning reaching the panel for a run with no profile — the page's
  own robot picker only offers named profiles (5.3), which always carry
  `driveBase` numbers, so that path was not reachable by hand without
  editing a profile out of Firestore. It is covered directly in Python
  (`test_headless.py`, `test_drive_module.py`) instead. No Save or
  save-remote button was clicked, so nothing reached the team's Firestore;
  the preview server was stopped afterwards.

  **Left for the robot session above:** confirming any of this against real
  firmware — nothing here touched `pythfinder/Export/driveModule.py`,
  `driveProgram.py`, or the quick-start repo's own hub-side code (5.6),
  which is where that confirmation has to happen.

- [x] **5.8 Retire the recorded format.** Once 5.7's robot session has
  passed and no run on the hub imports `Trajectory`: decide whether `hubModule.py` and the hub's `trajectory.py`
  go, or stay for a future spline step. Nothing else depends on them.

  **Decided 2026-10-04: both stay, for now, for different reasons.**
  - `hubModule.py` stays in the library. Nothing in the planner calls it
    since 5.7, but it is tested (`test_hub_module.py` still pins it against
    the hub's own files), small, and the only way to drive something a
    DriveBase cannot say — a real curve, if `inSpline` ever comes back.
    Deleting it saves nothing and loses that.
  - The hub's `trajectory.py` stays until `run_square.py`, the last
    recorded run in `runs.py` (run D), is regenerated or dropped. `run_a`,
    the team's only real run, is already DriveBase calls. Once nothing
    imports `Trajectory`, it can go from the hub program — and should, being
    the one file there a team member could mistake for current.

  *2026-10-04:* `run_square` regenerated the same way as `run_a` — its
  steps recovered from its recording and checked byte for byte — so no
  run in `runs.py` uses the recorded format now. Only `example_run.py`
  still imports `trajectory.py`. Both removed from the hub program the same day
  (quick-start `6fc25fa`), with `drivebase_test.py`'s test G, which drove
  the square through the old loop. `hubModule.py` stays in the library.

---

## Phase 6 — fixes from use (2026-10-05)

- [x] **6.1 A speed limit covers its whole step.** 4.5's from/to section
  was never what was wanted: a limit means "drive this step at N cm/s",
  nothing finer. Today it also misbehaves — reported: the generated file
  comes out as a speed change, a zero-length move, then the speed changed
  back. And the editor's default (20 cm/s) equals the default
  `straight_speed` (200 mm/s), so an untouched limit visibly does nothing.
  - Format: replace `speedLimits: SpeedLimit[]` on a step with one
    optional `speedLimit_cm_s: number`. Bump `version` to 3; migrating an
    old step keeps the slowest `cm_s` of its limits and drops from/to
    (and says so in the log on load).
  - Editor (`runEditor.ts`): one "speed limit" number box on drive /
    toPoint / toPose, empty meaning normal speed — no from/to boxes, no
    list, no "+ speed limit" button. Default to something actually slower
    than the robot's own speed.
  - DriveBase export (`driveProgram.py` `_emit_leg`): when the step has a
    limit, emit `settings(limit)` once before its straight and
    `settings(normal)` once after — no splitting the leg for it, so no
    zero-length straights. Actions still split the leg as now. Two limited
    steps in a row should not restore-then-reset between them. The turn
    on toPoint/toPose is angular, so it is not covered — say so in the
    editor's tooltip.
  - Planner side (`headless.py` `_add_speed_limit`): one constraint at the
    step's start, normal restored at its end, so the field preview and
    time estimate match what the hub does.
  - Tests: rewrite `test_speed_limits.py` around the new shape, plus one
    pinning the exact move list (settings, straight, settings — no 0mm
    straight) and one for the version-2 migration.

  **Done 2026-10-05.** The reported file (`run_a.py`: `settings(20)`,
  `straight(0, then=Stop.NONE)`, `settings(200)`) is what a 2 cm/s limit
  gives when its `to` sits a sliver past its `from`: `_emit_leg` cut the leg
  there, and the sliver rounded to 0 in the file. That is the likely cause;
  the saved run itself was not inspected. Now `_Moves.speed()` writes `settings()`
  only where the speed changes, and `_emit_leg` never splits for a limit.
  Also found and fixed: `PointSegment`/`PoseSegment.generate()` re-copied
  their built primitives with the primitives' original constraints, so a
  constraint added to a toPoint/toPose was dropped. A limit there never
  changed the preview, under 4.5 either. Now, when the constraint lands
  before the straight starts, the straight is rebuilt under the new
  constraints. A constraint part-way *into* the straight is still dropped,
  as before, but nothing in the run format can place one there any more.
  The editor default question went away: an empty box means normal speed,
  and a limit no slower than the robot's `straight_speed` is a warning.
  Python tests: 258 passed (256 before). Checked in the browser (`vite
  preview` of a fresh build with a freshly slimmed wheel): a planted
  version-2 run with two from/to limits on a Go to point opened as one
  2 cm/s limit with a note in the log and autosaved as version 3; the
  Python panel showed one `settings` before the straight and none between;
  typing 10, clearing the box, and typing 20 (warning shown on the step)
  all did what they should. Nothing was saved to Firestore.

- [x] **6.2 Opening someone's run replaces everything.** Clicking a run in
  "All saved runs" should make the page that run, completely, at once.
  Gaps in the current click handler (`refreshAllSaved` in `main.ts`):
  - Setting `ownerBox.value` in code fires no `input` event, so the
    "saved runs" dropdown keeps the *previous* owner's list and selection.
    Delete then acts on that stale selection but with the new owner — it
    can remove a same-named run from someone else's shared store. Refresh
    the dropdown and select the opened run.
  - Nothing shows while `openRemote` is in flight. Give the click
    immediate feedback and ignore a stale answer if another run was
    clicked meanwhile.
  - Reset what `loadRun` leaves behind: playback position/scrubber, the
    previous build result (`latest`, so Download .py cannot save the old
    run's file under the new name), the selected waypoint.
  - Bring the result into view — the list sits at the bottom of the panel.
  - Check in the browser that nothing of the old run (steps, robot, start,
    name, path, Python panel) survives the click.

  **Done 2026-10-05.** One gap beyond the list above: a build of the old
  run still in the worker when the click landed counted as "the newest"
  (the new request waits `SETTLE_MS` before it is sent), so it could draw
  the old run's path and Python over the new one. `planner.forget()` now
  drops any unanswered background request, and `loadRun` calls it. `loadRun`
  also clears `latest`, the path, highlight, step times and problems, the
  Python and chain views, and playback, so every way of opening a run gets
  this, not just the shared list. The dropdown is refreshed for the new
  owner and left with **nothing selected**, rather than selecting the
  opened run as planned above: that would put Delete one click away from
  removing someone else's run. Clicks show "opening…" at once, disable the
  button until the fetch answers, and only the newest click is loaded. The
  page scrolls back to the top, and the "opened" line is held until the
  build lands, because the log is cleared when it does.

  Checked in the browser (`vite preview` of a fresh build, read-only against
  the shared store, nothing saved or deleted): with a local run selected,
  Delete enabled and playback at 4.3s, clicking a shared run cleared the
  selection and disabled Delete. Then, in order: "opening…" with the button
  disabled; owner switched, Python "building…", Download disabled, playback
  at 0; then the new build. Two quick clicks loaded the second. Joey's
  `run_a` still had a 4.5 from/to limit, which 6.1's `upgradeRun` converted
  on open.

- [x] **6.3 Download the Python for any saved run.** A ".py" button beside
  each entry in "All saved runs" (and for the selected run in the "saved
  runs" dropdown): fetch the run, build it with `planner.build(run)` —
  which answers for that one run without touching what is on screen — and
  save its `module_text` as `<name>.py` via `saveModule`. Same rule as the
  main Download: if the build has errors, log them and save nothing.

  **Done 2026-10-05.** `downloadPython` in `main.ts` runs the fetched run
  through `upgradeRun` first, so an old run's limit converts the same way
  it does when opened. A run whose name is not a Python identifier is
  refused, since the hub imports the file by name. `planner.build()` no
  longer makes itself "the newest": it is answered through its own promise
  anyway, and marking itself newest meant a download would drop the page's
  own pending build undrawn. The startup build, the only other caller, is
  now skipped if a run was opened while Python was starting, for the same
  reason as 6.2's `forget()`. In the "saved runs" row, picking a run opens
  it (as before), so the `.py` there mostly saves an extra click.

  Checked in the browser (`vite preview` of a fresh build, read-only against
  the shared store; the download link was intercepted in the page so no
  files were saved): `.py` on Joey's `run_a` produced `run_a.py` with the
  converted limit noted in the log, and the page's own run, name, Python
  and owner box were unchanged. Editing the page and then pressing `.py` on
  Lyla's run within 200ms still drew the edit. A local run with an error
  logged the error against its step and produced no file.

- [ ] **6.4 Turn on one wheel.** "Turn to" gets a picker: on center (the
  spin every turn already was), on left wheel, on right wheel. A pivot holds
  that wheel still, so the robot swings around it and *moves* as well as
  turning: the middle of the axle follows a circle of radius track width / 2
  around the held wheel. Which wheel and which way the turn goes together
  decide forwards or backwards — right wheel held turning clockwise rolls
  forwards, anticlockwise backs up, and the mirror for the left wheel.

  **Written 2026-11-29.**
  - `AngularSegment` takes `pivot` (`turnToDeg(deg, reversed, pivot)`), moves
    the pose along that arc, and gives it the matching field velocity, so
    `TankKinematics.inverse` reads exactly 0 for the held wheel and the
    recorded export needed no change. A pivot runs at half the angular
    limits: the moving wheel is twice as far from the centre of rotation,
    and halving keeps its speed where a spin's wheels already are.
  - The run format stores `pivot` only when it is not center, so no existing
    run or golden changed. New goldens: `pivot_right`, `pivot_left`,
    `pivot_reversed`.
  - `driveProgram.py` moves its tracked `x, y` after a pivot (it otherwise
    only tracked heading on a turn), so a later toPoint/toPose aims from the
    right place — checked against `build_run`'s end pose. The move carries
    `"pivot"`; the file says `core.turn_to(deg, by, pivot="left")`.
  - A pivot warns, once per run, when the profile's track width and its
    DriveBase axle track differ by more than 1mm: the planner swings around
    one, the hub around the other. The built-in profile's 16 cm / 165.8 mm
    will trip it until the base is measured.
  - Hub side (quick-start `robot.py`): `turn_to` takes `pivot` and, off
    center, calls `arc(±axle_track/2, ±turn)` — `curve()` on firmware before
    3.6. Per the Pybricks docs a positive radius is a circle to the right
    and a positive angle is *forwards along it*, not a heading change, so a
    left pivot negates both. Checked with a stubbed DriveBase only.

  **Open until the hub says:** that `arc()` accepts a radius of exactly half
  the axle track and holds that wheel still with the gyro on; and that the
  robot ends where the planner draws it.

- [ ] **6.5 Slow a turn down.** A Turn row gets its own "speed limit" box in
  °/s, stored as `turnRate_deg_s` — a separate field from 6.1's
  `speedLimit_cm_s`, so the two units can never be read as each other.
  Turn steps only: toPoint/toPose already carry a cm/s limit, and a second
  number on one row would read as one more than it is.

  **Written 2026-11-29.**
  - Preview: `turnToDeg(..., max_rate_deg_s)` caps that one turn's angular
    speed (acceleration untouched). It only ever lowers the limit — for a
    pivot, below 6.4's already-halved one. Shared `turn_rate_of` refuses a
    rate that is not a positive number, or on a step that is not a turn;
    one no slower than the robot's own is a warning, as 6.1 does.
  - Hub file: `drive.settings(turn_rate=…)` before a limited turn. Every
    turn — toPoint/toPose's included — sets the rate it wants, written only
    on a change, because the hub keeps a turn_rate until told otherwise;
    the run ends by handing the robot's own back. The robot's own is the
    profile's `driveBase.turn_rate`, else 150 (`DEFAULT_TURN_RATE_DEG_S`).
  - Pivots on the hub: per Pybricks' `drivebase.c`, `arc()` drives at the
    default speeds and takes whichever of the distance (at `straight_speed`)
    and the heading (at `turn_rate`) would finish later, stretching the
    other to match — so lowering `turn_rate` slows a pivot too, and
    `robot.py` needed no change. One mismatch it shows up: an unlimited
    pivot on the hub runs at about min(150, 200 mm/s ÷ 80 mm) ≈ 143 °/s,
    while the preview plans 6.4's halved 75 °/s — the preview's timing of
    an unlimited pivot is about twice as long as the robot's.

- [x] **6.6 A step's speed can be faster than normal, not only slower.**
  Same fields (`speedLimit_cm_s`, `turnRate_deg_s`), so saved runs are
  unchanged; the editor's box is now just called "speed".

  **Written 2026-12-26.**
  - Both the preview and the hub file hold a speed to the robot's measured
    top speed (`max_velocity_cm_s`; for a turn, the wheels at that speed),
    with a warning. The old "no slower than normal" warnings are gone.
  - The preview's normal straight is 27.7 cm/s, the hub's 20. A speed between
    the two is previewed at 27.7, the same as normal, rather than slower
    (`_planned_speed`). Only for a robot without DriveBase numbers since 6.7.
  - Hub pivots: `arc()` is held to `straight_speed` too, so a faster pivot
    raises both settings. Any other pivot sets the robot's own straight speed
    first, so a drive's speed no longer leaks into the pivot after it.
  - Acceleration is unchanged, so short steps may never reach a high speed.
  - Not yet tried on the robot.

- [x] **6.7 Plan the preview at the DriveBase's own numbers.**
  `robot_from_description` takes `straight_speed`, `straight_acceleration`,
  `turn_rate` and `turn_acceleration` from a profile's `driveBase`, so the
  run length on screen follows what the hub is told to do.

  **Written 2026-12-26.**
  - Every run shows a new length, since the page always sends a profile.
    `"fll_team"` and bare planning numbers, which only old files and tests
    send, still plan at the library's defaults, so the goldens stand.
  - Pivots get limits of their own (`Constraints2D.pivot`): the slower of the
    turn settings and the straight ones over half the track, as `arc()` does.
    This ends 6.5's mismatch, the halved rate, for a robot with a DriveBase.
  - Speeds are held to the measured top speed; a zero is an error on the robot.
  - The chain view opens with a 1ms wait that states these limits, because
    the simulator's preset has the library's defaults.

---

## Run file format

As implemented in step 1.7, and step 5.3's addition of named robot profiles
and start positions. `version` follows step 5.2's own note above: this is
the one bump both steps share. Step 6.1's whole-step speed limit is version 3.

```json
{
  "version": 3,
  "name": "run_a",
  "robot": "fll_team",
  "steps_ms": 6,
  "start": { "x": -46, "y": -83, "head": 0, "name": "Left launch" },
  "steps": [
    { "type": "drive", "cm": 75,
      "actions": [ { "id": "a1", "at": { "cm": 35 },
                     "do": { "motor": "leftTask", "call": "run", "speed": 500 },
                     "label": "Left arm down" } ] },
    { "type": "wait", "ms": 600 },
    { "type": "turn", "deg": 90, "reversed": false },
    { "type": "drive", "cm": 30,
      "actions": [ { "id": "a2", "at": { "cm": -1 },
                     "do": { "motor": "leftTask", "call": "run", "speed": -500 },
                     "label": "Left arm up" } ] },
    { "type": "toPose", "x": -46, "y": -83, "head": 0, "speedLimit_cm_s": 10 }
  ]
}
```

- Step types: `drive` (cm), `wait` (ms), `turn` (deg), `toPoint` (x, y) and
  `toPose` (x, y, head). `turn`, `toPoint` and `toPose` take `reversed`. There
  is no heading-mode field — step 1.1 established those collapse on a tank
  drive. `turn` also takes an optional `pivot`, `"left"` or `"right"` (6.4);
  absent means a spin about the middle of the axle, as before. It also takes
  `turnRate_deg_s` (6.5); absent means the robot's own turn rate.
- An action says **when** with `at`: `{"cm": 35}` into the step, and negative
  values count back from the end of the step. `{"ms": ...}` is gone as of
  step 5.2 — a DriveBase split has no "so many ms in" to give it. `build_run`
  refuses one with a diagnostic naming the step rather than guessing a
  distance, so a run saved before this step (`version` 1, or an early
  `version` 2 from 5.3) can still load and show exactly what is wrong with
  it. On a `turn`, only `{"cm": 0}` means anything — it fires at the turn's
  own start, since a turn covers no distance; any other `cm` still fires
  there, with a warning pointing at the next step. On `toPoint`/`toPose`,
  `cm` is measured along the straight leg only — the turn-to-face before it
  (and, for `toPose`, the turn after it) adds no displacement to count
  against.
- `speedLimit_cm_s` (step 6.1), on `drive`, `toPoint` and `toPose` only, is
  the speed for the step's whole straight part, slower or faster than the
  robot's own (step 6.6); absent means the robot's own.
  The turns on `toPoint`/`toPose` are not affected — it is linear speed only.
  It replaced 4.5's `speedLimits` list of from/to sections, which `build_run`
  now refuses with an error; the page converts one when a run is opened
  (`upgradeRun` in `store.ts`), keeping the slowest of a step's limits.
- `do` and `label` are carried by the browser and written into the generated
  file in step 3; `build_run` only needs `id` and `at`.
- `do` is either a motor command (`motor`, `call`, `speed`, `angle`) or, since
  step 3.3, free-form code: `"do": {"code": "core.leftTask.run(500)"}`. Code
  becomes the action's function body verbatim, with no motor guard; a motor
  command gets `if core.<motor> is not None:` first, because it names one
  motor the file can check before touching it.
- `robot` is `"fll_team"`; a bare object of planning numbers (the pre-5.3
  shape, still read: `track_width_cm`, `max_velocity_cm_s`, and optionally
  `center_offset_cm`, `max_power`, `width_cm`, `length_cm`); or, since step
  5.3, a named profile with those same numbers nested under `planning` and a
  `driveBase` alongside them:

  ```json
  "robot": {
    "name": "Team robot",
    "planning": { "track_width_cm": 16, "max_velocity_cm_s": 64.3,
                  "center_offset_cm": -3.5, "width_cm": 19, "length_cm": 14 },
    "driveBase": { "wheel_diameter_mm": 56, "axle_track_mm": 160,
                   "straight_speed": 200, "straight_acceleration": 400,
                   "turn_rate": 150, "turn_acceleration": 300,
                   "use_gyro": true }
  }
  ```

  `robot_from_description` reads `planning` (or the object itself, for the
  older shape), and plans at `driveBase`'s speeds and accelerations when there
  is one (step 6.7). A run always carries a full copy, not a reference to a stored
  profile, so it means the same thing on a laptop that has never seen that
  profile — see step 5.3.
- `start.name` (step 5.3) is which named start position this came from, kept
  even once dragging the robot has moved it away from that start's own
  numbers. `build_run` does not read it; it exists for the browser's own
  pickers.
- `version` lets us migrate old saved runs when the format changes. 1 → 2 is
  step 5.3's format (this section), landed ahead of step 5.2's own reason for
  the same bump — see 5.2's note above. 2 → 3 is step 6.1's speed limit.

---

## Found along the way

None of these are caused by this work, and none of them block it.

- [x] **The joystick heading PID divided by zero.** Fixed in `5e4dd06`: the gap
  is checked before dividing, and the previous derivative is held when no time
  has passed. Original report below.

  `PIDController.calculate()`
  divides by the time since the previous call, in whole milliseconds. Two calls
  inside one millisecond means a `ZeroDivisionError`, and at the simulator's
  1000 FPS ceiling that is reachable: 199 of 200 back-to-back readings share a
  millisecond. It predates this work — `pygame.time.get_ticks()` behaved the
  same way, and step 1.2 kept the semantics deliberately. It only bites under
  joystick control, which is presumably why nobody has hit it. A guard that
  skips the derivative term when no time has passed would fix it; doing so
  changes simulator behaviour, so it wants a deliberate decision.
- [ ] **The team's own run overhangs the table by 7mm.** The new mat check in
  1.6 reports it, and it is not a false alarm: turning on the spot at the launch
  area swings a corner 11.8cm from the middle of the robot — `sqrt(7² + 9.5²)` —
  while `x = -46` leaves only 11.15cm to the edge of a 114.3cm table. So during
  the final turn home, a corner of the robot sits 0.7cm past the edge of the
  mat. Worth checking against the real table, where the border wall may or may
  not be in the way; moving the start pose 1cm inwards would clear it.
- [x] **`rotate_by` reflects as well as rotating.** Fixed: both
  `mathEx.Point.rotate_by` and the free `rotate_by` now compute
  `y = x·sin + y·cos`. The method still mutates and returns `self` — that was
  deliberate, not left over. Every sibling method on `Point` (`round`,
  `negate`, `set`, `flip_coordinates`) already mutates and returns `self`, and
  `robot.py`'s one real caller (`center_offset.copy().negate().rotate_by(...)`)
  already calls `.copy()` first, which only makes sense if it expects
  mutation — so matching the class's own convention was the fix, not a copy
  nobody asked for.

  The holonomic field-centric joystick path in `core.py` *was* compensating
  for the mirror: it rotated two half-vectors by `+head` and `-head` and
  added them, a combination that happened to cancel the old bug out exactly
  (checked numerically over 2000 random stick/heading samples — the old
  two-rotation formula and a single correct rotation of the combined vector
  agree to the last bit). That workaround is gone; it is now one `rotate_by`
  call on the combined vector, which reproduces the exact same simulator
  behaviour. Pinned with `tests/test_rotate_by.py`: `Point(1, 0)` turns a
  quarter-turn into `Point(0, 1)`, matching the convention
  `__how_far_off_the_field` in `trajectoryBuilder.py` already used (`forward *
  cos - left * sin, forward * sin + left * cos`) rather than depend on the
  buggy method — and `Point(1, 1)` at 60° (both coordinates nonzero, so the
  old sign bug cannot hide behind a zero) pins a value that the pre-fix
  formula actually got wrong. No golden changed: nothing in the trajectory
  maths calls `rotate_by`.
- [x] **The swerve export is malformed.** Fixed: `(power, 2)` is now
  `round(power, 2)`, so a swerve robot's file reads `46.66 30.0` rather than
  `(46.66, 2) 30.0`. No existing golden exercises the swerve branch — the
  team drives tank — so `tests/test_wheel_speeds_export.py` builds a tiny
  `SwerveKinematics` robot and a one-state run directly (no
  `TrajectoryBuilder`/`Simulator` needed, since `TrajectoryGenerator` only
  wants a `RobotConfig` and some `MotionState`s) and pins the exact exported
  line, plus a `"(" not in text` check for the bug's own shape. A third test
  exports the same state through `TankKinematics` to confirm the branch every
  golden actually runs was not touched. All existing goldens pass unchanged.
- [x] **The `Trajectory` class shadows the `Trajectory` package.** Fixed, by
  keeping the class out of the top-level namespace rather than renaming
  anything: `pythfinder/__init__.py`'s `from .Trajectory import *` still runs
  first (everything else it pulls up is unaffected), but is now followed by
  pulling the subpackage back out of `sys.modules` and rebinding `Trajectory`
  to it. `from . import Trajectory` does *not* do that, and was tried first —
  it resolves with `getattr()`, which by then already finds the class sitting
  on the `pythfinder` module and just hands it straight back.

  Nothing in this repo does `from pythfinder import Trajectory` expecting the
  class — the only place that name is constructed is inside
  `TrajectoryBuilder.build()`, and the one spot that shows the class by that
  name (`fll_run_template.py`) is commented-out example text — so there was no
  public name to preserve for it, and no caller to change. The class is still
  reachable, just not shadowing the subpackage: `from
  pythfinder.Trajectory.trajectory import Trajectory`.

  Verified with `tests/test_trajectory_package_import.py` (the exact
  previously-failing form now imports, `pythfinder.Trajectory` is a module
  again, and `from pythfinder import Pose, TrajectoryBuilder` — what every
  real caller uses — still works), the full suite (`uv run python -m pytest
  tests`, unchanged pass count beyond the new tests), `python -c "import
  pythfinder"` and importing `pythfinder.core` plus constructing a
  `Simulator()` (both headless, with `SDL_VIDEODRIVER=dummy`), and a built and
  slimmed wheel imported with only itself on `sys.path` in a fresh
  interpreter, where `pythfinder.headless.build_run()` still runs a simple
  drive step end to end.

## Open decisions

Decide when we reach the step named. The recommendation is the default.

| Decision | Step | Recommendation |
|---|---|---|
| Run self-hosted (VPS, or at home behind a Cloudflare tunnel), or serve as a static deploy? | 2.1 (first deploy) | **Decided 2026-09-13: a static deploy.** The page has no server-side logic — everything still runs in the browser through Pyodide, per decision 2 — so there is nothing a host needs to *do*, only files to serve. `docker compose`/`nginx.conf`/`Dockerfile` stay as the local dev/test path, not the deploy path. Which static host, specifically, is the next row — that turned out not to be settled by this decision alone. |
| Which host actually reaches the team? | 2.1 | **Decided 2026-09-13, twice.** First: Cloudflare Pages, on the reasoning above — `.github/workflows/deploy-pages.yaml` builds and deploys it, and Cloudflare Access was going to front it exactly as it would a tunnel hostname. Then it turned out **the team's own network allows `*.firebaseapp.com` but not `*.pages.dev` at all** — the kids literally cannot reach a `pages.dev` domain, which no amount of Access configuration fixes. Landed on **Firebase Hosting** as the deploy the team actually uses (`.github/workflows/deploy-firebase.yaml`, landing on `pythfinder-planner.firebaseapp.com`), with the Cloudflare Pages deploy kept running alongside as a mentor-only mirror rather than torn out — it costs nothing to leave, and is useful from anywhere that *can* reach it. **Retired 2026-10-04:** its Cloudflare API token lapsed, so every deploy came with a failed run beside it, for a copy nobody on the team could reach. `deploy-pages.yaml`, `_headers` and `_redirects` are gone; Firebase is the only deploy, and `firebase.json` already had the same cache rules and catch-all rewrite. Saved runs (see step 2.8's revision) work identically from either host, since the page talks to Firestore directly from the browser rather than to anything host-specific. |
| Gate the site with Cloudflare Access, or skip gating? | 2.1 | **Decided 2026-09-13: skip it.** Access is identity-based — email one-time codes, or an IdP login — and no team member has an email to receive one. The site relies on an unlisted URL instead: adequate for what this actually needs to guard against (per decision 2, "keep strangers from stumbling onto it," not a real adversary), and it is a run planner, not a system with anything sensitive in it. This decision was made moot for the primary deploy anyway once Firebase Hosting replaced Cloudflare Pages as the one the team uses — Firebase Hosting has no equivalent to Access at all on the free plan. Saved runs are scoped by a self-declared name instead of an authenticated identity — see step 2.8's revision. |
| Upstream the headless refactor to omegacoreFLL/PythFinder, or keep it in our fork? | end of 1 | Offer upstream once goldens prove nothing changed |
| One fixed team robot, or editable robot settings? | 5.3 | **Decided 2026-09-27: several named profiles, addable by anyone from the page**, alongside named start positions. Runs keep their own copy of the numbers. No mentor toggle for now — the Firestore rules are open anyway (see 2.8), so a toggle would only hide the form, not protect anything. |
| How `run()` gets the data on the hub (`fromValues` vs a module self-import) | 3.1 | Whichever works on the hub; test both |

## Risks

- **Silent behaviour change in the refactor.** Mitigated by the golden files in
  1.1, captured before any edit.
- **First load, and where it comes from.** Step 1.8 measured 3.6s for the
  Pyodide runtime and 1.5s to install the library, fetched from a CDN on a home
  connection. Served from our own container it should be no slower, and cannot
  be blocked by a school firewall. The library's wheel is 0.11MB once slimmed —
  13.5MB unslimmed, which is why `tools/slim_wheel.py` exists. Cached after the
  first visit either way.
- **The host has to be reachable, and has to stay up.** Self-hosting trades "a
  CDN might be blocked" for a longer chain that all has to work: the venue's
  internet, Cloudflare, the tunnel, and the container. A competition gym is
  where that chain is weakest. The service worker in 2.9 covers planning
  offline; anything kept only on the host — the shared runs in 2.8 — is not
  covered by it, and wants a backup.
- **An expired Access session looks like a broken app.** The team opens the
  planner and gets a login page, or worse, a half-working one if the service
  worker has cached around it. Worth deciding how long sessions last before the
  kids meet it mid-practice.
- **Hub heap.** Each run is roughly 6 bytes per exported state (about 16 KB for
  the template run) in the recorded format. Several long runs in one program
  add up, hence 4.6 — struck once phase 5 removed the recorded data
  altogether (step 5.7): a DriveBase file costs a few hundred bytes, not
  kilobytes, so this risk is retired along with 4.6, not just mitigated.
- **`DriveBase` turns out less repeatable than the follow loop.** Unlikely,
  since it closes the loop on distance and the follow loop does not, but it is
  the premise of phase 5, so 5.1 measures it before anything is built.
- **Kids writing blocking custom actions.** Blocks cannot block; the code editor
  warns. The hub-side behaviour stays as documented in `fll_run_template.py`.

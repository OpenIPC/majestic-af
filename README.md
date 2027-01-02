# majestic-af

Out-of-core **autofocus / PTZ engine** for the majestic IP camera streamer,
loaded as a runtime plugin.

majestic keeps the parts only it can provide — the vendor ISP focus statistic —
and hands the motor work to this plugin. The contrast-autofocus search, the
motorized-lens actuator protocols, and the worker threads all live here, so they
can evolve independently of majestic's core.

## How it plugs in

majestic `dlopen`s `/usr/lib/majestic-af.so` and drives it with a few commands
(`autofocus`, `ptz`, `zoom`) over a tiny C ABI (`include/majestic/af_plugin_abi.h`).
A `schema` command tells majestic which settings the plugin has — today, the
list of motor drivers — so they appear in the WebUI without a change to
majestic when a driver is added here. The
plugin resolves the focus value and a few helpers back from the majestic
executable at load time. Nothing links majestic; the two sides only share one
header.

The plugin owns the motor wire outright — it is the only writer on it. Zoom,
focus, pan and tilt, the autofocus pass and the lens's magnification all go
through one actuator behind one mutex, so a manual move can preempt a running
search cleanly instead of interleaving with it. The wire itself — a serial tty
for Pelco lenses, or SPI + GPIO for the MS41908M — sits behind an actuator vtable
(`include/actuator.h`).

## Build

Cross-compile against the same OpenIPC toolchain as majestic:

```sh
cmake -Bbuild -DCMAKE_TOOLCHAIN_FILE=<majestic>/tools/cmake/toolchains/<cc>.cmake
cmake --build build
```

This produces `majestic-af.so`. Copy it to `/usr/lib/majestic-af.so` on the
camera. It is picked up when `ptz.enabled` is set and the majestic
binary was built with plugin-symbol export enabled; otherwise majestic falls back
to its built-in engine, so a missing or mismatched plugin degrades rather than
breaks.

## Status

Works on HiSilicon (the focus statistic is implemented there). The actuator is
chosen at runtime by `ptz.actuator`, behind a small backend vtable
(`include/actuator.h`):

- `pelco-xm` (the XiongMai near-Pelco variant, the default, field-tested) and
  `pelco-d` (standard Pelco-D) — UART byte-frame protocols over a serial tty; the
  lens MCU reports magnification on the same RX line.
- `anjoy` — the Anjoy MC800S lens board (SigmaStar SSC338Q + IMX415, 57600 baud):
  Pelco-D frames. The board runs its own contrast autofocus on focus statistics
  the plugin streams to it, built from the core's focus-zone grid
  (`sdk_get_focus_zones`) once per frame, as the stock firmware does. It takes no
  commands after power-up until it has seen one. Focus is the board's own, so the
  plugin books no after-zoom pass for it (`/autofocus` still runs one, and Near/Far
  stop the board's search until the next zoom or pan). Pan and tilt are relayed to
  its RS-485 head. Magnification comes from the board's zoom readout, the
  on-screen text ("1X" to "36X") it sends while the zoom turns.
- `ms41908` — the Panasonic MS41908M lens stepper the Xiongmai HI3516D_N81820
  boards (HiSilicon Hi3516A V100) drive over SPI + GPIO, with no UART MCU. It has
  no magnification report, so the plugin derives it from the zoom position it
  dead-reckons itself. Motion needs majestic to be streaming (the MS41908M steps
  on the ISP's VD timing). Ported from the OpenIPC/motors `ms41908-lens` tool; the
  zoom→magnification and parfocal curves are calibrated on hardware.
- `visca` — a lens MCU that takes Sony VISCA over a tty (camera address 1): the
  Xiongmai N51813L 18x zoom block (Hi3518CV100), whose MCU sits on `/dev/ttyAMA0`
  at 9600 and needs its "init camera" frame from a boot script before majestic
  starts. Zoom and focus only; focus is the MCU's own, so the plugin books no
  after-zoom pass for it (`/autofocus` still runs one). Magnification comes from
  polling CAM_ZoomPosInq, mapped through a curve measured on that block. It uses
  `ptz.port`, so a head beside it needs a port of its own (`ptz.headPort`, below).
- `gpiostep` — pan/tilt heads whose two steppers hang straight off SoC GPIOs with
  no motor MCU (Goke GK7205V510 PTZ cameras), through OpenIPC/firmware's
  `gpiostep.ko`. Pan and tilt only; the head's travel and directions come from
  the `ptz.head*` keys (the table below), and with `headCalibrate` it homes into
  both stops once per boot -- slowly (`headPanCalibrateSpeed` /
  `headTiltCalibrateSpeed`, 62/41 steps/s by default), however fast
  `headPanSpeed` / `headTiltSpeed` let the head run. A move's speed (the
  core's `ptz` command `<verb>:<ms>:<speed>`, 1-100 % of that top rate) scales the
  step rate; the capability line says `speeds=1-100` where it does. With a travel
  known and `headCalibrate` set the head has presets: a preset stores the counted
  position, in `/etc/gpiostep.presets`, and a go-to drives pan and tilt back to it.
  Preset 1 is home: the seek at boot ends there, and until an operator stores it, home
  is the middle of the travel. A preset is not stored while the head turns. While the
  seek runs the line carries ` calibrating=1` and moves and presets answer
  `unavailable`.
- `kmotor` — the Xiongmai V200 series' pan/tilt heads (XM530V200, XM533,
  XM535) through their motor driver, `/dev/motor`: the vendor `kmotor.ko` or
  OpenIPC's `open_motor.ko`, which OpenIPC/firmware loads when `motor_params` in
  the boot environment names the board's pins (the `gpio_pin=` string of the
  stock firmware's `loadpublic`). The driver steps the coils itself, so a verb is
  one ioctl; all eight directions, at a speed. The position is reported when the
  module swept the head into its ends at load (`auto_test=1`, its default).
- `ms32006` drives a pan/tilt head and an IR-cut filter from one MS32006 stepper
  driver (a TMI8150-family part) on I2C, with the register map the Reolink E340's
  vendor firmware uses. Pan, tilt, the diagonals, day and night; both axes turn at
  the same time. The `ptz.head*` keys (the table below) describe the chip and the
  head; with none set the chip is looked for on `/dev/i2c-2` at 0x10 and no travel
  is known. A move
  starts slow and climbs, since a tilt motor lifting the head stalls when started at
  speed, and slows down the same way before it ends. It runs as counted segments of
  about 40 ms, each queued in the chip while the one before it runs, so the motor does
  not pause between them. A stop takes up to about 0.2 s with the default rates and
  ramp, and up to about 0.4 s at 1600 steps/s with a ramp of 300, most of it braking.
  When a move ends, its motor is switched off, as the vendor firmware does, so a head
  at rest draws no current through its motors. A chip that gets too hot switches its
  outputs off by itself; the move ends there, the log says so, and the axis has to be
  calibrated before it moves again.
  With a travel known, the position comes from the file the last run wrote when the
  head came to rest (`/tmp/ms32006.pos`, or a persistent `headPositionFile`), and moves stop
  short of the ends; until then the axis moves unclamped and `ptzpos` leaves it out.
  At open the head is driven into its stops only on a board that sets `headCalibrate`,
  and only on an axis the saved file does not cover, because repeated stop hits have
  latched this chip. A calibration turns both axes at once, each by its whole travel and
  a little more into the stop, wherever the head was: the chip cannot tell when a stop is
  met. The motor is switched off there, so the stop pushes the head back to where
  it rests, and steps are counted from that. The count drifts if steps are missed, so a
  board can ask for an axis to be calibrated again once it has turned `headRecalibrateSteps` (off by
  default) and the head has stood still for `headRecalibrateIdleMs` (30 s); the head
  then goes back to where it stood. With `headCalibrate` set it does the same after a
  move whose next segment came too late, which stops the motor from speed and can lose
  steps; without it, the axis stays still until an operator calibrates it. A restart of
  majestic with no saved position calibrates it too. Where a travel is known the head has presets: a preset stores the
  counted position, in `/etc/ms32006.presets` (or `headPresetFile`), and a go-to drives
  pan and tilt back to it. Preset 1 is home: calibration ends there, and until an
  operator stores it, home is the middle of the travel. An operator can ask for a
  calibration at any time (`ptz` command `calibrate`, at `/ptz?move=calibrate`), offered as
  ` calibrate=1` on the capability line wherever an axis has a travel;
  `ptz.headCalibrate` only decides whether the head is calibrated unprompted at open. It
  covers every axis with a travel, an axis left without a position by a seek that did
  not finish included, and ends at home. Asked for while the head calibrates by itself,
  that seek is widened to every axis and ends at home. While any calibration runs the line carries
  ` calibrating=1`, the pan/tilt verbs and presets answer `unavailable`, `ptzpos` leaves
  the axes out, and the seek is reported as one move on both axes with its longest
  time. A stop ends only the one at open: the WebUI sends a stop on every button
  release. A go-to of the whole pan travel takes longer than
  `ptz.presetMs`; the head goes on to the preset and reports its own motion.
  `day` and `night` pulse the filter coil for 300 ms with the motor
  idle: a move in progress stops for it and then goes on. majestic's
  night mode sends them at each switch. The chip times its steps from a 15 MHz clock the SoC provides; without
  it the chip answers on the bus and runs nothing, and the backend logs `no 15 MHz
  reference clock`, reports no motion, and refuses moves until a new start-up finds
  the chip running.

The board's head (`gpiostep`, `ms32006`) is described under `ptz` in
majestic.yaml, the only configuration file; the settings page offers the same keys.
A rate of 0 is the head's own.

| Key | Default | Heads | |
|---|---|---|---|
| `headPanTravel`, `headTiltTravel` | 0 | both | steps from stop to stop; 0: not known, so no limits, no position, no calibration |
| `headPanLeft`, `headTiltUp` | true | both | the motor's forward direction turns the head left / up |
| `headPanSpeed`, `headTiltSpeed` | 0 | both | top rate, steps/s (gpiostep 62/41, ms32006 600) |
| `headCalibrate` | false | both | seek the stops unprompted: once per boot (gpiostep), at open with no saved position (ms32006) |
| `headPanCalibrateSpeed`, `headTiltCalibrateSpeed` | 0 | both | the seek's rate, steps/s, never faster than the top rate |
| `headPanFrame`, `headTiltFrame` | 0 | gpiostep | steps that turn the picture by its whole width / height |
| `headDevice`, `headAddress` | `/dev/i2c-2`, 0x10 | ms32006 | the chip's I2C bus and 7-bit address |
| `headPanStartSpeed`, `headTiltStartSpeed` | 0 | ms32006 | the rate a move starts and ends at, steps/s (350) |
| `headRampSteps` | 60 | ms32006 | steps from the start rate to the top rate, and back; 0 runs at speed throughout |
| `headCalibrateOver` | -1 | ms32006 | steps the seek runs past the travel; -1: the head's own |
| `headRestore` | true | ms32006 | take the position the last run saved |
| `headRecalibrateSteps`, `headRecalibrateIdleMs` | 0, 30000 | ms32006 | calibrate an axis again after this many steps, once the head has stood still this long |
| `headPositionFile`, `headPresetFile` | `/tmp/ms32006.pos`, `/etc/ms32006.presets` | ms32006 | where the position and the presets are kept |
| `headPanDegrees`, `headTiltDegrees` | 0 | both | the angle each axis turns through from stop to stop; 0: not known |
| `lensFovH`, `lensFovV` | 0 | any lens | the picture's field of view at the widest zoom, degrees; 0: not known |
| `lensProjection` | `rectilinear` | any lens | how the field narrows as the lens zooms: `rectilinear` or `equidistant` (strong barrel distortion) |

Where the board has measured no `headPanFrame`/`headTiltFrame`, the plugin works the
frame out from the travel, the travel in degrees and the field of view at the zoom
the lens is at now: `2·atan(tan(fov/2) / magnification)` of the travel's degrees for a
`rectilinear` lens, and `fov / magnification` for an `equidistant` one. The
capability line then says ` frame=WxH`, which narrows as the lens zooms in, and the
core offers ONVIF RelativeMove in the field-of-view space. ` turn=1` beside it says
the plugin takes `ptzturn`, a turn given as a share of the picture. The plugin works
out the steps itself, so a turn may be longer than the 1000 steps of one `ptzstep`.
It answers `unavailable`, and moves nothing, when either axis takes no move now, or for
more than one frame on an axis whose position is not known: that one has no limit to
stop at.

A camera with two motors on two wires -- a speed dome whose zoom/focus lens and
pan/tilt base are separate (the HI3516D_N81820 dome: an MS41908M lens on SPI, a
Pelco-D base on UART1; OpenIPC/firmware#2385) -- names the base in `ptz.head`
beside the lens in `ptz.actuator`:

```yaml
ptz:
  enabled: true
  actuator: ms41908     # the lens: zoom, focus, autofocus
  head: pelco-d         # the base: pan and tilt
  port: /dev/ttyAMA1    # the head's serial line
  baud: 9600
  address: 1
```

Pan and tilt go to the head, everything else to the lens, one verb at a time as
on a single wire (a pan stops a zoom, and the other way round). The capability
line is one line for both, with ` head=<protocol> headstate=ready|closed` at the
end. `head` is `none` by default, and a camera that leaves it so is driven
exactly as before. Today the head can be `pelco-d` or `ms32006`; a head on the
lens's own transport, or beside a lens that already pans, is refused. Day and night
stay with the lens, except beside an `ms32006` head, which drives the filter coil and
takes them (below).

Where the lens holds `ptz.port` itself (`visca`), the head goes on its own port,
`ptz.headPort`: another tty, or `tcp://host:port` for a base whose RS-485 pair
hangs off a serial gateway on the network (an SBC or a serial server that copies
the bytes onto the pair at the base's rate):

```yaml
ptz:
  enabled: true
  actuator: visca       # the lens, on /dev/ttyAMA0
  port: /dev/ttyAMA0
  baud: 9600
  head: pelco-d
  headPort: tcp://192.168.1.20:4001
  address: 1            # the head's Pelco address
```

A tty `headPort` runs at `ptz.headBaud`, or at `ptz.baud` when that is 0 (the
default); a `headPort` that names `ptz.port` again is no port of its own. Over
TCP the host is an IP address, not a name (a lookup cannot be bounded, and the
dial runs where a stop waits for it), and the line speed and the RS-485
turnaround are the gateway's, so `headBaud` and `rs485Pin` are not used. A
gateway that closes or resets the connection is dialled again for the next
frame. One that vanishes silently (power, cable) is noticed by TCP keepalive
and a 2 s user timeout. A frame queued just before that may still be lost: TCP
says the bytes left the camera, not that the base got them. A gateway that
cannot be reached is tried again at most every 2 s, with 300 ms for the whole
dial. On the capability line the head's port follows its other tokens as
` headport=<port> headaddr=<n>`, also while it is closed. `headPort` is ignored
when the UART backend is the lens. A gateway can be as simple as `socat
TCP-LISTEN:4001,reuseaddr,fork FILE:/dev/ttyUSB0,raw,echo=0,b2400` on the SBC.

A head on an RS-485 bus needs its transceiver turned round for every frame.
`ptz.rs485Pin` names the GPIO that does it: high while a frame goes out, then
low once the last byte has left the UART. It is off by default (-1), and a pin
that cannot be driven leaves the port closed rather than sending into nothing.
The serial pads themselves are the board's to mux.

A pan/tilt head's stored positions (a Pelco-D head's own, or the `ms32006`
backend's) are reachable through the `ptzpreset` command (`set:<n>`, `go:<n>`, `clear:<n>`), offered as
` presets=1-<N>` on the capability line where the pan/tilt motor has them.
`ptz.presetMax` (default 32; many bases use 33 and up for menu calls, 0 offers
none) bounds N, and a go-to holds the head for `ptz.presetMs` (default 4000 ms)
while it travels, ending without a stop so the head is not halted short.

A continuous lens board that tracks its lens badly after a zoom has three
settings of its own. `ptz.focusSearchMs` (default 4000 ms) is how far either
side of where the board left focus the search goes when it finds nothing close
by. `ptz.focusMinRise` (percent, default 0: worked out from the picture) is how
far a peak must stand above the blurred picture to count as focus.
`ptz.zoomOutSettleMs` (default 0: as after a zoom-in) is how long autofocus
waits after a zoom-out for the board to finish moving focus by itself. An
SSC377D with a pelco-xm board sold apart from its lens (OpenIPC/majestic#373)
uses 16000, 50 and 25000.

An IR-cut filter whose coil sits behind a motor chip, rather than on SoC pins
the core drives itself, follows majestic's night mode where its backend sets
`ircut_follows_night` (`include/actuator.h`). At each switch the core sends
`daynight:day` or `daynight:night`, and the plugin pulses that verb on the motor
that carries day/night, if it declares it, before it books the refocus. A head
that declares it carries day/night itself, operator verbs included; otherwise
they stay with the lens. Only a motor already open is pulsed, so a switch never
opens a port. The `ms32006` backend declares it, as `ptz.actuator` or as `ptz.head`.
The Pelco lenses' `day`/`night` are aux commands to the lens MCU and are sent only
when an operator asks. Night mode acts only when it
switches, so an operator's `/ptz?move=day` holds until the next switch.

`ptz.panInvert` / `ptz.tiltInvert` turn the pan/tilt motors the other way, for
a head mounted so that every arrow moves it backwards even with the picture set
upright (the core turns each direction by the picture's mirror and flip, which
say nothing about how the base is mounted).

The `ms41908` backend's lens geometry defaults to the 16x LENS_LH13 lens of the
varifocal HI3516D_N81820. Another lens on the same chip sets its own:
`ptz.lensZoomSteps` and `ptz.lensFocusSteps` (end-to-end travel in microsteps),
`ptz.lensZoomMax` (the ratio at the tele end), `ptz.lensZoomReversed` (the zoom
motor's home stop is the wide end), and `ptz.lensSwap` (zoom and focus on each
other's motor). `ptz.lensHome` drives both axes into their end stops when the
lens opens -- a seek that stops a margin past the position the last run saved,
and covers the whole travel only when there is none -- and then zooms back to
where the last run left it, for a lens whose
photo-interrupters read nothing useful; focus goes back too, to the position the
last run saved, even across a reboot (a homed origin makes it boot-independent). The chip
steps only on the sensor's frame timing, so the backend moves nothing, homing included,
until the sensor streams (`ms41908: waiting for the sensor to stream ...`). An axis that
has not found its home stop yet moves toward it only: away from it nothing bounds the
travel, so FAR or the away zoom is refused until a seek has found the origin. The backend logs each axis's position
at the end of every move (`ms41908: zoom at N of M ...`), which is how a lens's
travel is measured on the camera. Between moves the lens stays held, with its coil
current lowered to a third of full scale.

The lens is described by `ptz.lens*` keys in majestic.yaml, the only configuration
file; the settings page offers them. A board that sets none is the Hi3516A board
the backend was written for.

| Key | Default | |
|---|---|---|
| `lensSpidev` | `/dev/spidev1.0` | the chip's SPI device |
| `lensSpiMode`, `lensSpiHz` | 0, 5000000 | clock polarity and phase (0..3) and rate; LSB first and chip select high are always set |
| `lensHisilicon` | true | the Hi3516A pinmux, chip-enable GPIO, VD_FZ GPIO and done interrupt, through `/dev/mem` |
| `lensStrobeGpio` | -1 | with `lensHisilicon` off: the sysfs GPIO number of VD_FZ, exported if needed |
| `lensResetGpio` | -1 | with `lensHisilicon` off: the sysfs GPIO number of the chip's reset, pulsed low when the lens opens |
| `lensIrcut` | false | the chip is an MS41929 and its DC output moves the IR-cut filter, which then follows night mode (`/ptz?move=day` and `night` move it by hand) |
| `lensIrcutInverted` | false | the filter's two directions are swapped |
| `lensZoomUnits`, `lensFocusUnits` | 4 | PSUM units per counted step (the gear ratio); a burst never exceeds 255 units |
| `lensZoomInverted`, `lensFocusInverted` | false | the motor's direction bit is wired the other way |
| `lensZoomSteps`, `lensFocusSteps` | 2610, 1280 | steps from stop to stop |
| `lensZoomReversed`, `lensFocusReversed` | false | the home stop (position 0) is the wide / far end, not tele / near |
| `lensZoomMax` | 16 | magnification at the tele end; may have a fraction (2.9) |
| `lensSwap`, `lensHome` | false | zoom and focus swapped; home both at start |
| `lensStopClear` | 100 | steps a move stays off the home stop |
| `lensWaitStream` | true | hold every move until the focus statistic reads |
| `lensAutofocus` | true | off: book no autofocus pass after a zoom (`/autofocus` still runs one) |
| `lensTrack` | empty | zoom-to-focus table, `zoom:focus,...` in steps from the home stops, zoom ascending |
| `lensFocusBacklash` | 0 | steps of slack in the focus gear on a reversal, which autofocus takes up when it lands; 0 is the built-in estimate (80) |
| `lensZoomOvershoot` | 0 | steps a zoom-out is carried on past where it stops and brought back, to take up the zoom gear's slack; 0 is off |
| `lensSweepLag` | 0 | frames between a focus position and the focus reading that shows it, in hundredths (205 is 2.05 frames); set, autofocus sweeps the lens and reads every frame where the core has a frame clock; 0 is off |

With a `lensTrack` table, focus follows every zoom along the table (straight lines
between its points, flat past its ends), on the same VD_FZ pulses as the zoom. A
focus move by hand or by an autofocus pass sets how far off the curve focus sits, and
later zooms keep that distance. After homing with no saved focus, focus goes onto the
curve.

Focus moves on the zoom's own pulses, up to one burst of focus steps for each burst
of zoom steps. Where the curve is steeper than that, focus falls behind while the zoom
moves and catches up after it stops; on the steep part of a curve the catching up can
take a few seconds. With `focus_units=20` a focus burst is 12 steps and a zoom burst
with `zoom_units=16` is 15, so any stretch of the curve that moves focus more than 12
steps for 15 of zoom lags. A focus command preempts the catching up.

The zoom gear has slack, so after a zoom-out the lens sits more tele than its count,
while the table was measured approaching each point from the wide side. With
`zoom_out_overshoot` the end of a zoom-out carries on wide that many steps and comes
back tele as many, all inside the one move, so the zoom comes to rest approached from
wide. Set it above the slack. Near the wide end the zoom-out carries on only as far as
there is room, and a zoom-out that ends at the wide end comes back by nothing. Any
command while it carries on or comes back ends it where it is. That includes a second
stop, such as an ONVIF Stop sent after a timed move or a button released after the
move's deadline has already stopped it. The zoom then keeps its slack, and its count
stays exact. On a lens whose zoom homes at tele, homing takes the zoom back to where
the last run left it by driving wide, so that return ends with the same overshoot.

This example is an NT98566 camera with an AN41908 on SPI 1, VD_FZ on GPIO 227 and no
done signal. The travels, the magnification and the table were measured on its lens,
the table for a subject 3 m away, approaching each point from the wide side. Its zoom
gear has about 25 steps of slack, which the overshoot of 40 takes up.

```yaml
ptz:
  actuator: ms41908
  lensSpiMode: 3
  lensSpiHz: 4000000
  lensHisilicon: false
  lensStrobeGpio: 227
  lensZoomUnits: 16
  lensFocusUnits: 20
  lensZoomInverted: true
  lensZoomSteps: 1044
  lensFocusSteps: 1290
  lensZoomReversed: true
  lensZoomMax: 1.88
  lensHome: true
  lensStopClear: 8
  lensWaitStream: false
  lensAutofocus: false
  lensTrack: 8:872,158:659,308:450,443:313,593:208,750:133,900:92,1044:67
  lensZoomOvershoot: 40
```

Focus-value support on other SoCs (Ingenic T31 has the metric) widens where the
plugin is useful.

## Listening for clicks

A stepper that clicks is skipping or stalling, so a motor test on a camera runs
under `tools/clickguard.py`. It listens through another camera's microphone (any
majestic camera with audio enabled, `/audio.pcm`) placed next to the one under
test, and stops the test on the first click.

```sh
export CLICKGUARD_PASSWORD=...                # the cameras' web password
tools/clickguard.py selftest --mic MIC        # MIC's speaker ticks; every tick must be heard
tools/clickguard.py run --mic MIC --dut DUT -- ssh root@DUT sh /tmp/test.sh
tools/clickguard.py listen --mic MIC          # print what it hears, until ^C
tools/clickguard.py analyze rec.pcm --rate 48000   # a recording saved with --save
```

It needs Python 3 with numpy and scipy.

**Before** a test, `run` runs `selftest` with the run's own rate, bar and
calibration, and starts nothing unless it passes (exit 3). Its reference is a tick
train on the microphone camera's speaker -- which proves the microphone, not where
it stands -- or `--ref-cmd`, a command that makes exactly `--ref-clicks` clicks at
the device under test, which proves both. More clicks than that fail too, as does a
reference still running at `--ref-timeout`. It then listens to the quiet room and
sets its bar over what the room does by itself: high-passed at 2 kHz, the 1 ms
envelope; never under 150.

**During** it, a click is an impulsive rise over that bar, over within 40 ms; a
motor's steady whir is not one. The first click, or the microphone stream ending,
aborts:
- the test is killed;
- the device under test gets a PTZ stop;
- its init script's `supervise` loop is killed, which would otherwise start
  majestic again and home the lens;
- majestic is killed, so the chip gets no more VD pulses;
- its hardware watchdog is disarmed (`V`), which would otherwise reset the board.
Then majestic stays down until it is started again. `run` exits 2 when it aborted.

**Setting it up:**
- Put the microphone camera within arm's reach of the lens, not across the room.
- Audio on, input volume around 40.
- Run `selftest`; its last line says how far over the bar the ticks arrived.

On an HI3516D_N81820 dome measured so, the end stops arrived at 240-1300 (bar 150),
and the lens in motion, after the drive fix, stayed under the room's own background.
A camera with no speaker of its own -- that dome has none -- is covered by the
microphone camera's speaker next to it, or by a `--ref-cmd` that clicks there.

## Contributing

`master` is protected — please open a pull request. CI builds the plugin and runs
the offline af2 model test on every PR; run it locally with
`cmake -Bbuild && cmake --build build && ctest --test-dir build`. See `CLAUDE.md`
for the architecture, the ABI contract, and the one hard rule (thread teardown
before `dlclose`).

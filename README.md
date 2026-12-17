# Vortex Cooler
![Vortex Cooler portal](images/portal.png)

*Live controller portal*

This is a project to create a platform to study and develop temperature control systems and to create the perfect beverage chiller along the way.  Originally this was a single project, but it became too large and complex to manage so it's been broken up into several smaller sub-projects.  To reduce wires all the components use WiFi to exchange information and to provide a web based portal for monitoring and control.  As one of the goals was a platform for developing and testing control systems it's convenient to have the controller of a running system setting on your desk. 

A minimum working chiller hardware requirements:

- A cold tower - the cold side tower / pump
- hot tank - the hot side tank / pump
- peliter water block enclosure - enclosure that holds the water blocks and peliter modules
- main controller - handles the PID controls / data collection from the other modules / graphs / GUI interface
- adc/thermister reader - Reads the temperature from the 8 channels via an ADS1256 24 bit ADC and publishes the data via a WiFi portal
- pwm switcher - Controls the output power to the peliters.  Receives commands over WiFi to set PWM duty percentage.

The following sub-projects add additional features:

- fan controller - Controls and monitors the fan speed of four 4-wire fans via WiFi.
- power monitor - Monitors the voltage, amperage, and wattage used by the system and publishes the data via WiFi.

There are several software sub-projects as well.

The main controler uses a system of control modules.  There is currently static, bang-bang, standard pid, and my work in propgess contoler (custom).  There are also test modules and it's easy to add new ones. 

The main controller 

All of the sub projects have open source (GNU v3) firmware (Arduino) and enclosure (OpenScad) available. 

## Vortex Cold Tower

The tower has three parts:

- **Lid**: a short piece of 5" OD clear acrylic tube with a printed bottom ring and top cap. It's hinged to the tank.
- **Tank**: a 5" OD acrylic tube between a printed top ring and a base. The top ring has the tangential 1/4" NPT inlet. The base has a paraboloid drain funnel, and the pump's 1/2" NPT port screws straight into it.
- **Stand**: the tank sits on the stand, and the pump hangs underneath it. A sleeve joins the stand to the base.

| Closed | Open |
|---|---|
| ![Assembly, lid closed](images/assembly-closed.png) | ![Assembly, lid open](images/assembly-open.png) |

The model is [`scad/vortex-tank.scad`](scad/vortex-tank.scad). It needs [BOSL2](https://github.com/BelfrySCAD/BOSL2) for the NPT threads. Choose what to render with the `part` setting, from the Customizer or the command line:

I used 5" diameter 1/4" wall acylic tube because that's what I had on hand.  I cut a piece about 280mm long for the main tower and another around 80mm long for the lid. I then used aquarium silicone sealant to seal the top/bottom to the tube.  I liked the clear tube look, but it would be easy to just 3d print a tube.  All the 3d printed parts were make with Tinmorry PETG-GF because I like it.  You can use what you want.  I did spray some clear acrylic paint on the parts that stay wet, ie. the top/bottom of the tower/tank.

The NTP ports need to have a tap run through them to clean up the printed theads.  Be careful to not cross thread the plastic threads and use plenty of PTFE thread tape.  If you take your time and are careful you can make leak free NPT joints.
```
openscad -D 'part="tank_top_ring"' -o tank_top_ring.stl scad/vortex-tank.scad
```

| `part` | What it renders |
|---|---|
| `assembly` | Everything in place. The tubes and hinge pin are shown as ghosts. `lid_open` sets the lid angle. |
| `lid` | `lid_bottom_ring` + `lid_top_cap` |
| `tank` | `tank_top_ring` + `tank_base` |
| `stand` | `stand_body` + `stand_joiner` |

Every part except `assembly` renders in its print orientation, sitting on the bed.
The tube lengths set the height of the tank and of the lid.

### Hinge

The hinge is built into the tank top ring and the lid bottom ring, so nothing needs gluing.
The pin runs just outside the wall, one knuckle radius below the tank's top face.
The tank knuckles hang under that face. The lid knuckles reach down past it, on the outside of the tank wall.
The lid swings from 0 to 180° without hitting anything.
For the pin, use two M3x35 screws.

| Closed | Open |
|---|---|
| ![Hinge closed](images/hinge-closed.png) | ![Hinge open](images/hinge-open.png) |

The cross-sections below show a lid knuckle at 0°, 60° and 120°, then a tank knuckle:

![Hinge cross-sections](images/hinge-sections.png)

### Printing without supports

Print both hinged rings upside down. Every knuckle then grows straight up from the part. Their sloped faces are 45° chamfers or gussets, and the pin holes are teardrops.

| Lid bottom ring | Tank top ring |
|---|---|
| ![Lid bottom ring in print orientation](images/print-lid-bottom-ring.png) | ![Tank top ring in print orientation](images/print-tank-top-ring.png) |

The inlet boss on the tank top ring has a 45° ramp, so it also prints upside down without supports. The roof of the horizontal 1/4" inlet hole bridges.

![Inlet port boss](images/inlet-port-boss.png)

### Parts

| Lid | Tank | Stand |
|---|---|---|
| ![Lid parts](images/parts-lid.png) | ![Tank parts](images/parts-tank.png) | ![Stand parts](images/parts-stand.png) |

## Peltier frame
You only need one frame style.  There are two in the scad folder.  My first version used 4 peliters and each had it's own pair of 40x40mm waterblocks and a NTC temperature sensor on each water block so the hot side and cold side temperatures of each peliter could be measured. The four hot tubes went into a 5 port manifold and the four cold tubes went into another manifold.  Thats a lot of wires, tubes and manifolds to manage and a lot of surface area for heat to move through. I put the whole thing in a box and filled the box with perlite for insulation.  It was big, messy and inefficent, but with two temperature sensors per peliter, a bad peliter was easy to detect.

My second version was a much more streamlined version and it's the one I would recomend new build use.  It used a pair of 40x200mm water blocks and 5 peliter modules. Although I lost the ability to measure hot/cold temperatures on a per peliter basis, the performance was vastly superier.  The detection of a bad peliter now requires running a test procedure of basicly turning off all peliters except one and monitoring the system as you cycle through all the peliters.  

[`scad/peltier-quad-single.scad`](scad/peltier-quad-single.scad) is a frame that holds a row of Peltier modules. Each module is sandwiched between two 40 mm water blocks, or between a water block and a copper plate or heat sink. Each half of the frame is a threaded plate with a water-block plate on top. A threaded plug screws into each 40 mm hole and presses that stack together. M3 screws through the pocket corners hold the two halves together. The bottom half has hex nut pockets and the top half has round screw-head pockets.

![Peltier frame assembly](images/peltier-assembly.png)

| `part` | What it renders |
|---|---|
| `assembly` | Both halves closed, with the plugs in place |
| `layout` | All three parts side by side |
| `frame_bottom` | Bottom half, with hex nut pockets |
| `frame_top` | Top half, with round screw-head pockets |
| `plug` | One compression plug. Print one per Peltier per side. |

`num_cols` and `num_rows` set the grid size. The default is 4 × 1.
Every part except `assembly` and `layout` renders in its print orientation: threaded plate down for the frames, and thread down for the plug.

| Frame bottom | Frame bottom, underside | Frame top, underside |
|---|---|---|
| ![Frame bottom](images/peltier-frame-bottom.png) | ![Frame bottom underside](images/peltier-frame-bottom-underside.png) | ![Frame top underside](images/peltier-frame-top-underside.png) |

| Plug | Plug, pressing face |
|---|---|
| ![Plug](images/peltier-plug.png) | ![Plug pressing face](images/peltier-plug-face.png) |

## 200 mm water block clamp

[`scad/200mmWaterBlock.scad`](scad/200mmWaterBlock.scad) clamps a row of Peltiers between two 40 × 200 mm water blocks. Each block sits in its own printed holder. Each pocket is 1 mm deeper than its block, so the two holder faces stay 1.4 mm apart and leave an air gap between the hot and cold sides. The hose ports come out through slots in one end wall.

M3 screws go down through 3.5 mm clearance holes in the top holder and self-tap into 2.8 mm holes in the bottom holder. Under each bottom hole is a hex pocket for an M3 nut, as a fallback if a thread strips. For self-tapping, use M3 × 40 screws. To reach the nut, use M3 × 45.

| `part` | What it renders |
|---|---|
| `assembly` | The clamped stack. Set `explode` to pull it apart and show the blocks and Peltiers. |
| `top` | Top holder, with 3.5 mm clearance holes |
| `bottom` | Bottom holder, with 2.8 mm tapping holes and nut pockets |
| `both` | Both holders side by side |

Print both holders with the pocket up. The only overhang is the small bridge over each nut pocket.

| Assembly | Exploded |
|---|---|
| ![Clamp assembly](images/waterblock-200mm-assembly.png) | ![Exploded clamp](images/waterblock-200mm-exploded.png) |

| Hose-port end | Both holders | Nut pockets under the bottom holder |
|---|---|---|
| ![Hose-port slots](images/waterblock-200mm-ports.png) | ![Both holders](images/waterblock-200mm-parts.png) | ![Nut pockets](images/waterblock-200mm-nut-pockets.png) |

## Controller and sub-projects

The cooler is run by the main controller in [`arduino/peliter-ai-v12`](arduino/peliter-ai-v12) (ESP32-S3). It reads the temperatures, drives the Peltiers and watches the fans, all over Wi-Fi, through these sub-projects. Each one has its own repository:

| Project | What it does | Default IP |
|---|---|---|
| Main controller (this repository) | PID control, TFT display and web portal | `192.168.8.50` |
| [thermistor-reader](https://github.com/swalker2600/thermistor-reader) | 8-channel thermistor monitor (ADS1256 and Wemos D1 mini) | `192.168.8.51` |
| [pwm-switcher](https://github.com/swalker2600/pwm-switcher) | 5-channel MOSFET PWM switch that drives the Peltiers | `192.168.8.52` |
| [fan-controller-4ch](https://github.com/swalker2600/fan-controller-4ch) | 4-channel 4-wire PWM fan controller with RPM readout, for the radiator fans | `192.168.8.53` |
| [power-meter](https://github.com/swalker2600/power-meter) | Wi-Fi DC power meter (INA228) | `192.168.8.54` |
| [vreg-modbus](https://github.com/swalker2600/vreg-modbus) | Wi-Fi to Modbus bridge for a ZK-6522 buck regulator on the Peltier supply. Optional: the controller trims the supply voltage so the Peltiers run near 100 % duty. "Voltage control" (web page, or `vregVctl` in `/api/config`) instead runs the switcher at 100 % and sets the power with the voltage alone, for A/B comparisons with PWM | `192.168.8.55` |

All of them use gateway and DNS `192.168.8.1` on a `/24` network. To use other addresses, change `STATIC_IP` at the top of each sketch, or set `USE_STATIC_IP` to 0 for DHCP. If you move a sub-project, also change its address in the main controller (`READER_HOSTS`, `SWITCHER_HOST`, `FAN_HOST`, `POWER_HOST` and `VREG_HOST`).

### Board settings for the main controller

The main controller needs these settings in the Arduino IDE's **Tools** menu. The IDE doesn't save them with the sketch and sometimes resets them, so check them before every upload. With the wrong flash size or PSRAM setting the firmware builds and uploads, but it won't run.

| Setting | Value |
|---|---|
| Board | **ESP32S3 Dev Module** (esp32 core by Espressif, 3.3.x) |
| Flash Size | **8MB (64Mb)**. The controller is an ESP32-S3 N8R2 (8 MB flash, 2 MB quad PSRAM). Never the 4MB default. |
| PSRAM | **QSPI PSRAM**. The R2 modules have quad PSRAM. *OPI PSRAM* or *Disabled* won't run. |
| Partition Scheme | Anything. The sketch's own [`partitions.csv`](arduino/peliter-ai-v12/partitions.csv) is always used, and it fills the 8 MB flash exactly. |
| Everything else | Leave at the defaults. |

The same settings are saved in [`sketch.yaml`](arduino/peliter-ai-v12/sketch.yaml), which `arduino-cli` uses when you compile from the command line:

```
arduino-cli compile --upload -p /dev/ttyUSB0 arduino/peliter-ai-v12
```

Every sketch reads its Wi-Fi network from a `secrets.h` next to the sketch. Copy `secrets.h.example` to `secrets.h` and fill in `WIFI_SSID` and `WIFI_PASSWORD`. `secrets.h` is in `.gitignore`, so it is never committed.

## Peltier supply voltage test

Run on 2026-12-16 to find which supply voltage cools the tank fastest and which uses the least energy. The tank was warmed to 15 °C with the coolers off, then pulled down to -3 °C with the Static engine and voltage control on, so the switcher stayed at 100 % and the regulator set a steady DC voltage. The voltage changed every 5 minutes in a shuffled order (6, 12, 8, 11, 7, 10, 9 V, repeated), so the tank's own cool-down cancels out. The cooling rate of the tower (T0) in each slice, skipping the first 90 s, was fitted against temperature for each voltage. The whole pulldown took 2 h 38 min.

Cooling rate of the tower in °C per minute (negative is cooling, positive means the tank warmed). Power is at the power meter, after the regulator.

| Volts | Watts | 12 °C | 8 °C | 4 °C | 0 °C | -2.5 °C |
|---|---|---|---|---|---|---|
| 6 | 56 | -0.25 | -0.15 | -0.05 | +0.06 | +0.12 |
| 7 | 77 | -0.29 | -0.19 | -0.10 | 0.00 | +0.06 |
| 8 | 102 | -0.35 | -0.25 | -0.15 | -0.05 | +0.01 |
| 9 | 129 | -0.38 | -0.28 | -0.18 | -0.09 | -0.02 |
| 10 | 160 | -0.41 | -0.32 | -0.23 | -0.14 | -0.08 |
| 11 | 193 | -0.44 | -0.35 | -0.25 | -0.16 | -0.10 |
| 12 | 230 | -0.47 | -0.37 | -0.28 | -0.18 | -0.12 |

Energy per degree of cooling, Wh per °C (lower is better, "-" is not cooling):

| Volts | 12 °C | 8 °C | 4 °C | 0 °C | -2.5 °C |
|---|---|---|---|---|---|
| 6 | 3.7 | 6.2 | 20.1 | - | - |
| 7 | 4.5 | 6.7 | 13.4 | - | - |
| 8 | 4.8 | 6.8 | 11.3 | 34.6 | - |
| 9 | 5.6 | 7.6 | 11.7 | 25.3 | 93.0 |
| 10 | 6.6 | 8.4 | 11.7 | 19.3 | 32.4 |
| 11 | 7.3 | 9.3 | 12.7 | 20.3 | 32.1 |
| 12 | 8.1 | 10.2 | 13.9 | 21.4 | 32.4 |

What it shows:

- **Higher voltage is faster at every temperature, up to 12 V.** No voltage in the range heated more than it cooled, but the gain shrinks: 11 to 12 V gives about 7 % more cooling for about 19 % more power. The point where more volts stop helping is above 12 V (under load the supply holds about 14.2 V, so about 13 V is the most this setup could test).
- **The most efficient voltage depends on the tank temperature.** With a warm tank, low voltages use the least energy per degree. Near 0 °C and below, 10 to 12 V cost about the same, and lower voltages can't get there.
- **Holding -3 °C needs at least about 9 V.** The lowest tower temperature each voltage can hold: 6 V about 2 °C, 7 V about 0 °C, 8 V about -2 °C, 9 V about -3.4 °C. 10 to 12 V reach well below -3 °C (extrapolated past the data).

This is a single run. The temperatures were logged from the controller's `/values` endpoint, which rounded them to 0.1 °C (the sensors themselves resolve far finer), so each 5-minute slope is a little noisy; fitting many slices per voltage smooths that out. The script, the raw log (one row every 10 s) and the fitted tables are in [`tests/`](tests/): [`sweep.py`](tests/sweep.py), [`sweep-2026-12-16.csv`](tests/sweep-2026-12-16.csv) and [`sweep-2026-12-16-summary.txt`](tests/sweep-2026-12-16-summary.txt).

# Vortex Cooler

## Vortex tank

The tank has three parts:

- **Lid**: a short piece of 5" OD clear acrylic tube with a printed bottom ring and top cap. It's hinged to the tank.
- **Tank**: a 5" OD acrylic tube between a printed top ring and a base. The top ring has the tangential 1/4" NPT inlet. The base has a paraboloid drain funnel, and the pump's 1/2" NPT port screws straight into it.
- **Stand**: the tank sits on the stand, and the pump hangs underneath it. A sleeve joins the stand to the base.

| Closed | Open |
|---|---|
| ![Assembly, lid closed](images/assembly-closed.png) | ![Assembly, lid open](images/assembly-open.png) |

The model is [`scad/vortex-tank.scad`](scad/vortex-tank.scad). It needs [BOSL2](https://github.com/BelfrySCAD/BOSL2) for the NPT threads. Choose what to render with the `part` setting, from the Customizer or the command line:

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
For the pin, use a 3 mm rod or an M3 screw, about 60 mm long.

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

## Thermistor reader

The 8-channel thermistor monitor (ADS1256 and Wemos D1 mini) has moved to its own repository, [thermistor-reader](https://github.com/swalker2600/thermistor-reader).

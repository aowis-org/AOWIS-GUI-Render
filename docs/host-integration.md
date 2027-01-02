# Host integration

How an application embeds Render and hosts the map. The two hosts today are
AOWIS-SERVER-GUI (Qt Widgets, native window) and AOWIS-GUI-Mobile (Qt Quick,
host context).

| | AOWIS-SERVER-GUI | AOWIS-GUI-Mobile |
| --- | --- | --- |
| Toolkit | Qt Widgets; WebAssembly canvas | Qt Quick (Android, Linux desktop) |
| Host class | `MapBgfxSurface` (`MapBgfxMapViewHost`) | `MobileMapView` (`QQuickItem`, `MapBgfxMapViewHost`) |
| Render target | `NativeWindow`: own `QWindow`, swapchain and frame loop | `HostContext`: Qt Quick's EGL context, Qt presents |
| bgfx sources | GUI's `external/{bx,bimg,bgfx}` (`AOWIS_RENDER_VENDOR_ROOT`) | Render's nested `external/{bx,bimg,bgfx}` |
| Renderers | Linux OpenGL + Vulkan, Windows D3D11 + OpenGL, macOS Metal, WASM OpenGL ES | Android OpenGL ES, Linux OpenGL |
| GeographicLib, MODEL | GUI's submodules | Mobile's submodules |
| Map server | REST, or the in-process server of the Standalone build | REST |
| Network | `NetworkRenderSnapshot` and symbology from the hydraulic model | none yet |
| Input | `MapWidget` navigation, editor tools, HUD routing | `MobileMapView` touch and mouse gestures, HUD routing |

## Embedding the CMake project

Add Render with `add_subdirectory(external/AOWIS-GUI-Render)` after the
host's own GeographicLib and MODEL targets, and switch on the libraries the
host needs:

```cmake
set(AOWIS_RENDER_VENDOR_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/external" CACHE PATH "")  # optional
set(AOWIS_RENDER_BUILD_MAP ON CACHE BOOL "" FORCE)
set(AOWIS_RENDER_BUILD_MAP_REST ON CACHE BOOL "" FORCE)
set(AOWIS_RENDER_BUILD_GEOMETRY_TESTS OFF CACHE BOOL "" FORCE)
add_subdirectory(external/AOWIS-GUI-Render aowis-render)
target_link_libraries(app PRIVATE AOWIS::RenderMap AOWIS::RenderMapRest)
```

- **One bgfx.** Render builds `bx`, `bimg` and `bgfx` from
  `AOWIS_RENDER_VENDOR_ROOT` (default: its own `external/`). A host that sets
  it to its own checkouts must pin the same revisions, or the committed
  shaders may not match. A process never links a second bgfx.
- **Renderers.** `AOWIS_BGFX_RENDERERS` selects what is compiled in and
  which shader families are embedded. Android and WebAssembly require
  `OPENGLES`.
- **GeographicLib and MODEL.** When `GeographicLib_STATIC` and `AOWIS::Model`
  exist before `add_subdirectory`, Render links them. Otherwise it builds its
  own submodules, or the ones at `AOWIS_RENDER_GEOGRAPHICLIB_SOURCE_DIR` and
  `AOWIS_RENDER_MODEL_SOURCE_DIR`.
- **Checkout check.** A host should fail configuration with a clear message
  when the Render checkout or its vendor submodules are incomplete (the GUI
  lists required Render files; Mobile checks the vendor headers).
- Adding production sources to Render needs a CMake re-configure in the host.

A geometry-only configuration without Qt and bgfx:

```sh
cmake -S . -B build-geometry -G Ninja \
  -DAOWIS_RENDER_BUILD_DEVICE=OFF \
  -DAOWIS_RENDER_BUILD_MAP_CORE=OFF \
  -DAOWIS_RENDER_BUILD_NETWORK_SCENE=OFF \
  -DAOWIS_RENDER_BUILD_GLOBE_MODELS=OFF \
  -DAOWIS_RENDER_BUILD_GEOMETRY_TESTS=ON
cmake --build build-geometry -j 8 && ctest --test-dir build-geometry --output-on-failure
```

It covers the pure geometry and recording-mock tests, not the Qt and bgfx
libraries.

## Hosting `MapBgfxMapView`

`MapBgfxMapView` is the complete map: 2D and globe, imagery, terrain,
network, labels, HUD, picking and terrain queries. Construct it with the
host's `MapModel`, a `MapBgfxMapViewHost` and the render target.

Every host:

- implements `MapBgfxMapViewHost`: `mapViewVisible()`, `mapViewFont()`,
  `mapViewPalette()`, `mapViewLayoutDirection()`, `mapViewFocusNavigationInput()`, and the area's logical
  size, device pixel ratio, screen, global position and cursor where the view
  has no window of its own (WASM, host context);
- forwards `handleHostShown()`, `handleHostHidden(minimized)` (true: the whole window, and a walk goes on afterwards), `handleHostResized()`,
  `handleHostChange(type)` (language, layout direction, palette, font) and, where the host owns
  the keyboard, `handleKeyPress()`, `handleKeyRelease()`, `handleFocusOut()`;
- gives every pointer event to the HUD first (`handleHudMouseEvent()`,
  `handleHudWheelEvent()`) and acts on the returned `HudPointer`; a consumed
  press keeps its moves and release;
- applies HUD commands from `setHudActionHandler()` (view mode, zoom,
  joystick, toggles, underground mode, download cancel, legend choices, map
  credits: open `Command::url` in a browser);
- injects settings and assets: `setTerrainDetailReductionSource()`,
  `setAntialiasingSamplesSource()` (MSAA 0 / 2 / 4 / 8 / 16, read live),
  `setAmbientOcclusionSource()` (around vehicles and people, on by default),
  `setGlobeModelImages()`, `setHudImages()`, `setHudNavigationKeys()` (pan
  and zoom keys, the globe's orbit and look hold keys),
  `setHudScaleProvider()`, `setGlobeHudStateProvider()`;
- reports its camera gestures to the HUD: `setHudNavigationGesture()` while
  an orbit or free look runs (the hint at the bottom), and may open the
  globe controls card for a first-run tip (`showHudGlobeHelpFor(seconds)`);
- sets the repositories (`setTileRepository()`, `setTerrainRepository()`)
  and, if it has one, the network (`setNetworkSnapshot()`, `setSymbology()`,
  `setVisualControlSettings()`).

### Ground exploration (optional host capability)

`MapGlobeWalking` in RenderView owns transient metric walking state and
constructs an explicit `MapGlobeEyePose`. Hosts can opt in to a Walk
button using `setHudWalkingAvailable(true)`, dispatch
`MapBgfxHud::Action::EnterWalkingMode`, and supply input through their
existing navigation controller. The command carries the activation
pointer position; the terrain under the screen crosshair is the start
point. On each navigation frame, call `advanceWalkingPhysics()` with the
walking state, right/forward input, elapsed time and run modifier. Render
owns the per-view terrain colliders and the Jolt virtual character; it
returns the simulated feet in the walking state while preserving look
angles. Publish the eye pose and geographic centre when the result is
`Moved`. `Waiting` freezes position until the complete local terrain
coverage has colliders, and does not accumulate missed time. Only
`Unavailable` (physics-disabled builds) should use the existing
`move()` and `walkingGroundHeightAtCoordinate()` fallback.

`MapGlobeWalkTransition` is the camera flight between the map and the walk. It does not hold up the
controls: publish its pose with `MapModel::setGlobeFlightPose()`, which only changes the picture,
and move its end every frame to where the walk (`globeEyePose()`) or the orbit camera is by now.
On the way down walking begins at `nearGround()`, 3 km above the ground or at once below that;
on the way up the map can be moved from the first frame. Clear the flight pose at the end.

The eye remains 1.7 m above the feet, and the geographical centre at the
player position preserves tile request priorities. The camera pose
identifies walking independently from a panorama pose; the HUD shows
the first-person controls.

The host owns pointer capture, configurable movement keys, frame timing
and mode exit. On Escape, focus loss or view switch it must release input
and clear the explicit eye pose, restoring ordinary map navigation. Do
not persist walking state as engineering-model data. Walking physics
uses the retained DEM surface and a fixed 60 Hz simulation; people and the
camera are shown between its last two steps, so they move evenly at any frame rate. Spawned
SHERP vehicles use a solid dynamic chassis with a Jolt vehicle
constraint and four independent cylindrical wheel casts, sized from
the loaded GLB's transformed, indexed geometry. Gravity, terrain contact and
inter-body collisions use the same fixed-step world as the player. New
bodies are placed clear of the sampled retained terrain beneath their
footprint. The model follows the simulated position and full rotation,
including when the player stands still.

Only bodies fully within the inner 200 m collision region are simulated;
the simulation pauses whenever terrain coverage is incomplete. Outside
that region or after leaving walk mode, vehicles retain their latest
Earth-fixed pose and velocities and resume from that state when the
world is recreated. Clearing vehicles removes their bodies as well.
Failed asset uploads do not create invisible obstacles. The view
supports up to 256 temporary vehicles. The 1500 kg mass and hull
proportions are provisional approximations, not measured SHERP
specifications. The four named wheel
subtrees in the GLB supply their actual nominal axle centres, radii and widths;
assets lacking a complete valid rig retain the bounds-based approximation. The tire
axles run along the model's right axis, leaving clearance beneath the
central hull and space between the axles. Each wheel has radius-scaled
travel (0.10 to 0.32 times tire radius), with provisional 2.6 Hz springs
and 0.8 damping ratio. The front
and rear tires on each side are chained together, without a metal track mesh.

Driving is split into a realistic machine and a virtual driver:

- `SkidSteerController` (a Jolt `VehicleController`) models one engine and
  shared transmission direction, a steering clutch and brake per side, and
  independent side speeds. A clutch or brake only removes a speed difference,
  up to the force it can carry, so slowing the inside side cannot drive the
  outside side faster and the sides can never counter-rotate. Every tire has
  one grip budget (friction ellipse) shared between traction and cornering,
  and builds up force with slip like a soft pneumatic tire.
- `VehicleDriver` turns the digital keys into gradual lever, throttle and
  brake movements on the fixed step. It feathers the inside lever until the
  vehicle turns at a rate that suits its speed (pivoting about the inside
  wheels at walking pace, about 3.5 m/s^2 of cornering at speed, less when
  turning uphill), eases off to about 5 m/s in a held turn, and limits
  wheelspin. It only moves the controls; neither part applies yaw torque or
  velocity to the chassis.

A drive request is forward/reverse and right/left in [-1, 1], not a target
speed. Steering alone while stopped adds a little throttle and pivots about
the braked inside wheels; while rolling it turns under braking. Releasing
everything coasts to a stop at about 1.2 m/s^2 (using the brakes on a
descent) and then holds. The opposite direction brakes before changing gear.
The run modifier boosts: twice the governed speed (18 instead of 9 m/s
forwards) with three times the engine power, which is beyond the real vehicle.
Grip and brakes stay the same, so boosted turns are wider; releasing the
modifier lifts the throttle until the normal speed is reached.
`parkVehicles()` applies full brakes at once; a parked vehicle ignores empty
requests until a key is pressed. Requests, lever positions and side speeds
are available from `World::vehicleDriveState()` for diagnostics.

Static ground has an explicit friction coefficient of 0.60. Combined with the
tire by geometric mean this gives about 0.69 g of traction. Engine power
corresponds to the SHERP's 44 hp diesel, but the driveline, clutch, brake and
tire values in `SkidSteerParameters` and `vehicle_tire_grip.h` are provisional
approximations, not measurements.
Terrain changes wake parked vehicles so support is recomputed, and removal
detaches both constraint and step listener.
Wheel casts still handle tire/terrain and tire/body support. Each simulated
vehicle also owns four character-only cylinder proxies based on its GLB
wheel rig, plus a compound of the SHERP's 14 formed mudguard sections.
Cylinders follow the same clamped suspension length as the rendered wheels;
all query bodies follow the completed chassis transform and are destroyed
with the vehicle during despawn, streaming or world recreation. These
kinematic proxies participate in virtual walking-capsule queries only,
not rigid contacts, suspension casts or chase-camera sweeps. This preserves
the existing driving dynamics. They are conservative geometric volumes,
not exact tread or sheet metal contacts, and are not intended to impart
vehicle motion to a passenger standing on a moving mudguard.
The four GLB wheel nodes (`wheel_FL`, `wheel_FR`, `wheel_RL`, `wheel_RR`)
and their descendants follow the matching Jolt wheel's rotation and
suspension travel. Their accumulated axle pivots include parent transforms;
mirrored left meshes use the same body-space rolling axis as the right.
The renderer retains static GPU buffers and submits a per-wheel transform
for each instance. Unsimulated placements without a snapshot use the rest
pose. The last wheel pose remains visible outside the local physics world,
and re-created constraints restore the spin phase while recomputing
suspension/contact state. The model shader still shades from its baked
mesh normals; tire deformation and parameter tuning remain separate. The physics shape origin remains at the overall bounds centre,
distinct from its provisional lowered mass centre. Earth-fixed chassis
pose and velocities are retained across rebases; wheel contacts and
spring solver state are rebuilt in the new world. The desktop host calls
`toggleVehicleDriving(walking)` for a click if `vehicleInteractionPossible()`, with the
spawn menu closed. A picture replaces the crosshair there (`setHudInteractionImage()`). This
boards the nearest slow upright vehicle within 2.6 m of its approximate
bounds. During driving the character capsule is removed and the ordinary
walking navigation tick instead mixes the same configurable movement
actions into skid-steer drive commands. The eye follows an elevated
chase camera with mouse-controlled orbit and a level horizon. The mouse wheel
changes distance and a middle click animates the requested orbit back to default.
C toggles between chase and the approximate first-person driver eye inside
the SHERP. The chase solver retracts or raises the orbit against collision
geometry, searches alternate azimuths when needed, and temporarily uses the
driver seat if no exterior orbit is viable. During incomplete collision
coverage the solver supplements its casts with retained surface-height
samples; unknown height does not imply flat terrain. Automatic emergency
transitions interpolate only when the intermediate pose and movement path
pass clearance checks; otherwise they cut to the accepted destination.
Everything works on slopes of up to 45 degrees and below 3.5 m/s: motorbike and
buggies are left at once, a SHERP brakes to rest first and then opens
(`readyToLeave()`). Clearance checks look for other bodies around the walking
capsule and along the animated access path before reserving an exit; the ground
itself is no obstacle as long as it is at most 0.95 m above or below the vehicle's
own ground at the landing.
Escape still returns directly to orbit. No driver state is persisted. Coverage interruption, focus loss and opening the
spawn HUD park all vehicles; recreated bodies also start parked. A
rejected input is not queued for a later body.

### Lighting of vehicles and people

`MapBgfxGlobeVehicleLighting` (`fs_globe_vehicle.sc`) lights the models
physically: the map's sun with a GGX highlight, light and reflections of sky and
ground, clear coat on paint and reflecting glass, then tone mapping that leaves
ordinary colours alone. It reads metallicFactor, roughnessFactor and
emissiveFactor from the GLB. Photo-textured materials may add a normalTexture and a
metallicRoughnessTexture (roughness, its green channel); with
`"extras": {"skinInRoughnessAlpha": true}` the alpha of the latter is the share of
living skin, which light penetrates a little; with `"thinnessInRoughnessRed": true` its
red is how thin the skin is, `exp(-thickness / 10 mm)`, and ears, nostrils and fingers
glow when the sun is behind them. `KHR_materials_iridescence` (without its textures) gives
surfaces colours that change with the angle. No tangents are needed. A base
colour texture of at most 64 x 32 pixels counts as our own colour ramp, whose
coordinates carry baked openness (u) and dust (v). Metallic factors above 0 and
below 0.5 mean painted metal and get the clear coat.

The silhouette atlas for shadows on the ground also has a D16 depth
attachment. Each model compares against up to three casters in it, itself
first, so models shade themselves and each other. Without sampled depth the
models stay unshadowed; if the program cannot be loaded, the plain model shader
draws them as before. Terrain and network do not change.

### The player's figure

The keys below are defaults; the host maps its own to them (`setWalkingKeyResolver()`,
`setHudWalkingKeys()`). C also works on foot: it switches between the player's eyes and a camera that
follows from behind, showing a walking figure. `MapGlobeWalking::outsideView()`
keeps the choice when boarding and leaving vehicles. The mouse turns the
camera, movement stays relative to it and the figure turns to where it goes.
The mouse wheel changes the distance, a middle click resets it (the host calls
`advanceCamera()` in every frame, which glides there); terrain and vehicles
between player and camera pull the camera in. Companions may stand between them, but
the camera is never inside anybody (`map_globe_camera_clearance.h`): it passes them in one
step, in front or behind.

With Caps Lock on, the player sees the own body in the first-person view, on foot, crouched and
in the driver's seat; off (the default), nothing about that view changes. The camera is then
between the eyes of the animated figure (`MapGlobeCharacterEyes`): neck and head turn
with the view, the arms do not, so looking down moves the eyes forwards and down in a curve, and the body
stays under the head and steps sideways and backwards instead of turning to where it goes. Face
and scalp are left out (`mapGlobeIndicesWithoutHead()`), hair and cloth that hang loose are
drawn, and the shadow is complete. Qt has no question for Caps Lock; `mapCapsLock()`
reads it from the native modifiers of every key event, so it is known from the first key on. A figure
needs the joints `neck` and `head`, and `eye_L` and `eye_R` for the exact place.

Holding the right button zooms in, on foot and in vehicles, and the wheel then sets
how much (`MapGlobeWalkingZoom`, 1.5 to 12 times, remembered). The host multiplies
`MapGlobeEyePose::magnification` by its factor and passes its share to
`MapGlobeWalking::setEyesShare()`: on foot the following camera goes
past the player's shoulder meanwhile, so that the figure is not in the way. It does
the same when an obstacle pushes it close; the figure is always drawn.

A click while walking moves no focus, and `MapWidget::inputFocusLost()` ends the
walk only if the keyboard is still outside the map's window a moment later.

The host supplies `:/characters/explorer.glb`: one skeleton of up to 256 joints,
meshes with JOINTS_0 (unsigned byte) and WEIGHTS_0 (float) and the looping,
in-place clips `idle`, `walk`, `run` and `air` with LINEAR or STEP keys. Phase 0
of `walk` and `run` is the landing right heel. Their strides are
`WalkStrideM` and `RunStrideM` in `map_globe_character.h`; that class blends
the clips by the distance actually covered. The GUI's figure is derived from the
Microsoft Rocketbox Avatar Library (MIT) and carries its licence text. A figure may
name its own strides as `"extras": {"strideM": 1.79}` of the clip.

Jumping takes three more clips, all optional: `jump` on the spot, `leap` out of a run, off the left foot
and onto the right one, and `leap_mirrored`. Each runs once, from bending the knees to standing or running
again, without the height of the flight, and names when the feet leave the ground and touch it:
`"extras": {"takeoffS": 0.3, "landingS": 0.9}`. In the air the vertical speed tells how far it is, so the
legs are ready when the ground comes; `jump` and `leap` are mixed by the pace. Standing, the player bends
his knees for 0.12 s before the feet leave the ground (`playerJumpPreparation()`); moving, he jumps at once.
A long fall goes over into `air`, which is also what a figure without `jump` shows all the time.

Everybody breathes (`MapGlobeExertion`): 13 breaths a minute at rest, up to 44 and deeper after running, climbing,
crawling or jumping, and it takes a while to get calm again. Running flat out exhausts within a minute; who then
stands still leans on his knees (loose cloth stays between hand and leg), later puts his hands on his hips, and is off at once when he moves.
`mapGlobeBreathe()` and `mapGlobeCatchBreath()` turn this into movement on top of the clips, for every figure with
the joint names of the built-in one; no clip is needed.

Without the file the camera still follows, but shows nobody.

`setPlayerFigureSource()` lets the host offer another GLB of this kind instead;
the built-in one is used if that is unusable.

A figure is read, decoded and prepared in another thread, so both sources must be safe to call there. Then
it goes to the graphics card in portions of 12 MB per frame (`MapBgfxGlobeVehicleGpu::prepareFigure()`,
`uploadPart()`). The map goes on meanwhile; the HUD shows a bar if it takes longer than 0.3 s, and the figure
appears when it is complete.

In a vehicle's chase view the same figure sits in the driver's seat and moves with
the simulated body; it is hidden in the cockpit view and when the camera falls back
to the seat. `mapGlobeSeat()` in `map_globe_character_seat.cpp` gives hips, grips
and pedals of each vehicle in its model's axes and has to follow the models.
`mapGlobeSeatedPose()` solves arms and legs from the figure's own bone lengths, so
people of different height fit; who would touch the roof leans back, who cannot reach
the grips bends forwards or rounds the back. This needs the joint names of the built-in figure (`pelvis`, `spine`, `spine1`,
`spine2`, `neck`, `head`, and with `_L`/`_R` `clavicle`, `upper_arm`, `forearm`,
`hand`, `finger1`, `finger4`, `thigh`, `calf`, `foot`, `toe`); a figure without them
walks, but does not show in vehicles. Seated, simulated cloth goes limp, lies over the
legs and on cushion, floor and frame (`mapGlobeSeatSupports()`, `MapGlobeCharacterCloth::sit()`).
With a turned handlebar the shoulders turn along; if an arm is still too short, he bends and slides forwards on the saddle.
On the motorbike it is split in the middle and flutters.

`MapGlobeWalking::setCrouch()` is held down like the handbrake: the capsule shrinks
from 1.80 to 1.25 m, the eyes come down, the pace drops to 1.3 m/s, and the player
stands up again as soon as there is room. No clip is needed; the animator bends the
legs of the others (joints `pelvis`, `neck`, `thigh`, `calf`, `foot`).

What a figure does while it stands still is up to a second file, `FigureFile::config`, JSON
(`MapGlobeFigureConfig`). Without it the clip `idle` goes on and on:

```json
{
  "version": 1,
  "idle": {
    "playerAfterS": 10,
    "rest": { "changeAfterS": [10, 20], "clips": ["arms_down", { "name": "hands_on_hips", "weight": 0.5 }] },
    "gestures": { "everyS": [15, 40], "clips": [{ "name": "yawn", "weight": 0.5 }, { "name": "look_around" }] }
  }
}
```

- `rest`: loops; he goes over from one into another after a random time between the two seconds.
- `gestures`: clips that are played once, now and then. The next one is chosen at random, but never the same again.
- `weight`: how often one comes, compared with the others. 1 if it is missing, 0 never.
- `playerAfterS`: how long the player's own figure stands still before it begins; 0 never. Others begin at once.

A figure's animations can also be chosen by hand, in the menu opened with Tab for the player's own figure and in the
menu of a person. Only a figure whose file asks for it offers that:

```json
  "animations": {
    "menu": true,
    "groups": [{ "name": "Dances", "clips": ["dance_slow", { "name": "dance_2", "title": "Fast" }, { "name": "bow", "repeat": false }] }]
  }
```

- `menu`: offers them; without it, or `false`, the menus do not mention animations.
- `groups`: shown in this order, optional. The gestures and resting poses of `idle` follow by themselves as "Gestures" and
  "Poses", without those that are in a group already. The names Dances, Gestures and Poses are translated.
- `title`: shown in the menu, also for the clips of `idle`; otherwise made from the clip's name, "Look around" from `look_around`.
- `repeat`: goes on until something else happens, as groups and poses do; gestures are played once.

It begins as soon as the figure stands and ends when it walks or does anything else, or with "Stop animation". The
player sees himself from outside meanwhile (`MapBgfxMapView::playAnimation()`, for `MapBgfxHud::Action::PlayAnimation`).

The same file may offer the figure in several outfits. They share the GLB, and everybody who looks like it shares
the vertices and images on the graphics card, whatever he wears (`MapGlobeFigureVariant`):

```json
  "variants": [
    { "id": "winter", "name": "Winter" },
    { "id": "summer", "name": "Summer", "without": ["coat", "scarf"], "colors": { "shirt": "#a03020" },
      "idle": { "rest": { "clips": ["arms_down"] } } }
  ],
  "options": [{ "id": "hat", "name": "Hat", "parts": ["hat", "hat band"] }]
```

- `id`: letters, digits, `-` and `_`; what the host remembers. The first one counts if there is none of that id.
- `name`: shown in the menu as it is.
- `without`: parts that are not there, by the name of their material in the GLB. What lies below has to be modelled. Cloth
  that is left out is not simulated either.
- `colors`: another colour for a part. Light and dark places of its image stay, and it is as bright as this on average.
- `idle`: instead of the one for all.
- `options`: what can be taken off, whatever he wears; at first it is on. Up to three, since each doubles the number of
  looks that are prepared. The id of a look without it ends in `.no-hat`.

The names are those of the clips in the GLB. What is wrong is left out and named in the log. Everybody has his own
order (`MapGlobeIdling`), and stops as soon as he walks, turns, crouches, lies down, jumps, is out of breath, is carried
or the player looks out of his eyes. Gestures should begin and end in about the pose of `idle`, with the feet where
`idle` has them, or they slide.

`MapGlobeWalking::setStance()` puts the player on hands and knees or flat on the ground
until another stance is set (`map_globe_posture.h`): the capsule shrinks to 0.90 and
0.72 m, the pace drops to 0.9 and 0.7 m/s (1.4 and 1.1 when running). Without room
overhead he gets up only as far as there is (`takenStance()`). The figure plays its clips
`crawl` and `prone`, driven by the distance covered like the others and with `strideM` of
their own, and lies along the slope; cloth goes limp, follows the legs
and lies on them and on the ground, in its full size (`MapGlobeCharacterCloth::lie()`). A figure without these clips crouches instead.

Other people are placed from the walk-mode menu, up to twelve, by a click on their picture
(`MapBgfxHud::Action::SpawnPerson` → `spawnPerson()`). The menu offers the explorer and the figures of
`setFigureModelSource()`; these are read, and their pictures drawn (`mapGlobeFigurePreview()`), in another thread
when the menu is first opened. `FigureModel::picture` and `keep_picture` let the host keep these pictures; the
explorer's is `:/characters/explorer-preview.png`. Who comes in several outfits (`FigureModel::config`) has a button
below his card to choose one (`Action::SetPersonVariant` → `setFigureVariant()`, `Action::TogglePersonOption` → `toggleFigureOption()`) for whom is placed next. A right click on somebody offers to make him the player character
(`Action::SetPlayerFigure` → `setPlayerFigure()`); the host remembers the ids given to
`setPlayerFigureChosenHandler()`. All who look alike share the images on the graphics card. Close to somebody and
facing him, a click opens his menu (`openPersonMenu()`, `closePersonMenu()`, `Action::ChoosePerson` →
`choosePerson()`), and he waits while it is open:

- *Stand here*: does not move or turn. So is everybody at first.
- *Move freely* (`MapGlobeStroller`): stands about, strolls within 15 m of where he was told so, and walks
  up to others to stay with them for a while.
- *Follow me* (`MapGlobeCompanion`): walks along the player's track at the player's pace, stops about two
  metres away, keeps apart from the others, steps aside, crouches and crawls with him, jumps where he is stuck
  and turns up behind the player if he lost touch. In a vehicle the followers take the seats there are
  (`mapGlobePassengerSeats()`), those who have been there longest first: one next to the driver, on the motorbike
  behind him, and in the SHERP six more on the two benches in the rear. The others stay behind and
  are back after getting off. In the closed cabin of the SHERP cloth and hair are simulated for a moment after
  sitting down and then only carried along, whatever the camera does, until they get out.
- *Remove*.
- *Place*: his hips go to the middle of the view, at most 15 m away, with his feet on the ground below
  (`placingPerson()`). The nearest he comes is where the bodies of the
  two figures would touch (`MapGlobeFigureSurface`); hair and cloth swing on the way and give way; the host passes the mouse wheel to
  `turnPlacedPerson()` and a click or Esc to `finishPlacingPerson()`. Put down, he stands there; otherwise he is
  back where he was.

Vehicles and people stay when the walk ends, until the view is closed or "Remove all" in the menu
(`Action::RemovePlaced` → `removeAllPlaced()`). Seen from above people stand still, up to 1500 m away, and
everything is put on the terrain as it is drawn there. While walking those who do not follow are simulated up to
45 m from the player and drawn up to 400 m. People are solid to each other and to the player; whoever stands is
not pushed aside. Without physics there are no other people.

"View" in the same menu: `Action::TogglePanini` → `setPaniniProjection()`, `Action::ToggleSmoothTerrain` →
`setSmoothWalkingTerrain()` (experimental, see `renderer.md`), and a slider for the height of the eyes,
`Action::EyeHeight` (number 0 to 1 → `eyeHeightAtM()`) and `Action::EyeHeightReset`. The host passes the metres to
`setEyeHeightM()` for the menu and to `MapGlobeWalking::setEyeHeightM()`, which also draws the player's figure on foot larger
or smaller; `setHudLengthFormatter()` puts them into the user's unit, and without it there is no slider. Room, speed and
seats in vehicles stay as they are.

Whoever falls off the motorbike, driver and passenger, or is hit on foot by a vehicle at 4 m/s or more, is a ragdoll until he lies
still (`World::addRagdoll()`, `MapGlobeTerrainPhysics::fallen()`): sixteen parts with the limits of real joints,
made from the pose in which he was drawn last (`MapGlobeCharacterRagdoll`). The player stays down until a movement
key is pressed anew, or may get up after 6 s if he keeps sliding; the others get up by themselves. He rolls onto his
belly where there is room to stand and gets up over hands and knees. Meanwhile `MapGlobeWalking::falling()` holds
and the camera follows his hips from outside in the direction it had, also if the player otherwise looks through
his own eyes. Hosts have nothing to do for this.
Cloth and hair then move with the body (`MapGlobeCharacterCloth::tumble()`), since `Fallen::feet` is smoothed for the
camera and metres behind in a fast fall.

`MapGlobeCharacterFace` moves the face on top of any pose: blinks, glances, a look at the
camera when it is in front of the figure and near, with the head turning along, small changes of expression,
breath when running. It turns joints below `head` which are not turned at rest: `eye`,
`lid_top`, `lid_fold`, `lid_bottom`, `brow_inner`, `brow_outer`, `mouth_corner` (each `_L` and `_R`)
and `jaw`; the header names their places and what counts as shut. Figures without them keep a still
face. The material extra `"eye": {"iris": 0.15}` draws an eyeball: the iris, of this radius around
the middle of the texture, is seen through the cornea. `"eyeShade": true` marks the shade that the
lids throw on it, drawn as it is (alphaMode `BLEND`).

The graphics card moves the vertices of people (`MapBgfxFigurePosing`, `figure_pose.sh`): they stay there as they are
at rest, once for all who look alike, and per picture each figure only sends a small RGBA32F texture with the matrices of
its joints and fibre points, and its simulated cloth. Where vertex shaders cannot read such a texture
`MapBgfxGlobeVehicleGpu::pose()` moves and sends every vertex itself. Beyond 8 m hair and cloth are simulated 30 times
a second at most, beyond 30 m the skeleton carries them, and from 5 m on fewer strands of hair are drawn.

Loose cloth (a coat, rain wear) can be simulated by Jolt (`MapGlobeCharacterCloth`, `physics/cloth.h`): a
skinned primitive with the float attribute `_CLOTH_FREEDOM` hangs from the
skeleton where the value is 0 and may otherwise move that many metres away from
where the joints carry it. `clothColliders` in the `extras` of the skin lists the
capsules it cannot enter: `joint` (index into the skin), `from` and `to` in the rest
pose, `radius`. It trails, swings and falls back to its shape; the ground is
taken as flat at the feet, and as the slope below the hips while somebody falls. Without physics the skeleton alone carries it.
`clothStiffness` in the same `extras` (0 falls softly, 1 is stiff like canvas, default 0.5) sets
how it folds and swings. Parts that should be limp all the same carry the optional float attribute `_CLOTH_SOFTNESS` from 0 (as the
material) to 1 (folds and creases freely).
Some 2000 vertices are enough: `mapGlobeRefineCloth()` puts one between every two of them for drawing, which
follows the curve of the simulated ones. Limp cloth lies in layers that stay apart.

Cloth and fibres give way to whoever stands or walks close by (`MapGlobeCharacterCloth::setNeighbours()`): his body,
as the capsules of `MapGlobeCharacterRagdoll::parts()`, pushes them inwards, and where the cloth of two
would overlap it is pushed apart half-way. The player's body does so in his own view, too. Cloth also gives way to the figure's own
forearms and hands, as far as its own body lets it.

`MapGlobeCharacterHands` avoids arm clipping: where a forearm or hand would go through cloth farther than `_CLOTH_FREEDOM`
allows, the arm is turned about the shoulder and the hand about the wrist. This works on the finished pose of an upright
figure, whatever the clip.

Fibres (hair, fur, rope) work the same way with strands: `extras.fibres` of the skin has accessors
`POSITION`, `JOINTS_0`, `WEIGHTS_0` and `FREEDOM` for the points along the middle
lines of all strands, root to tip, and `lengths`, the number of points of each strand.
Vertices of a fibre primitive carry the float `_FIBRE_POINT`, their place along these
points (2.5 is half-way between the third and the fourth), or -1 to stay with the
skeleton. Colliders with `"fibres": true` keep out fibres, all others cloth.

### SHERP articulated entrances and boarding

The host-provided closed GLB can optionally contain eight named front
entrance parts: the upper windscreen, lower hatch, nested folding ladder
and extension, and the two pairs of strut barrel/rod segments. A complete,
planar rig is required; incomplete or ambiguous rigs render statically.
The revised model also exposes an optional complete split rear rig:
`door_rear_upper` (+88 degrees), `door_rear_lower` (-90 degrees),
`door_rear_ladder` (+100 degrees) and its nested extension (-180 degrees).
Two pairs of strut parts and two pairs of cable segments follow the
attachment points. All hinge angles are signed local glTF X rotations.
The rear opening follows the authored phase boundaries 0, 0.65, 1.45,
2.10 and 2.65 seconds, and closes in reverse order. Older front-only or
single-rear-door GLBs retain front articulation only.
Both independent timelines drive the visible mesh and shadow silhouette.
The loader already retains accumulated rest transforms and flattened
parent indices. GPU upload assigns each moving subtree a rig slot, just
as for wheels. Rendering applies rigid rest-to-current deltas in
right/forward/up metres; the sign of the glTF local X hinge angle reverses
when swapping Y and Z. Nested ladder transforms include all parent hinge
motions; strut barrel and rod keep their geometry and follow the two
attachment points without scaling. No animated vertex buffer reupload
or new shader is required.

The per-placement reversible timeline opens the windscreen (-88 degrees,
0.75 s), hatch (+145 degrees, 0.80 s), primary ladder (+215 degrees,
0.90 s), and extension (+180 degrees, 0.60 s), in that order. Closing
traverses the same trajectory backwards; an interrupted preview can
reverse without a position jump. The same pose drives the visible model
and silhouette mask, whose conservative bounds include deployed parts.
Physics continues to use closed GLB bounds and wheel/mudguard proxies;
moving entrance articulation is visual only.

During walking, the desktop GUI Tab menu offers key 2 to inspect the
nearest stopped upright SHERP within 2 m of its approximate closed
bounds. The menu closes on success; repeat to close or reverse. This is
a visual-only preview. Moving vehicles close their previews;
leaving walking resets the rig. The entrance geometry test exercises the
signed sweep, timeline, nested pivots and struts, and GPU mock tests
cover submission of the articulated pose and silhouette.

A click near the stopped vehicle in its front approach sector starts
first-person boarding when the articulated rig is available. The physics
session reserves the grounded character, brakes the chassis, aligns the
camera to the ladder, opens the rig from its current pose, climbs while
ducking below the raised windshield, and turns into the driver's seat.
Closing starts once the camera passes the sill. Only after the closure
finishes is the character removed and cockpit driving enabled. Both
the final boarding sample and the occupied cockpit use the same
driver eye anchor at glTF metres (-0.36, 1.87, 0.98), coordinated
with the low front seat in the GUI SHERP generator. The
complete sequence takes about five seconds from a closed door (2x
playback). A shape-preserving quintic camera trajectory passes through
the climb keyframes with continuous velocity and acceleration; it no
longer stops at each one. A single smooth half-turn into the driver's
seat is independent of the positional keyframes. The independent manual
door preview retains its original timing. Input is
locked except a click to cancel (restoring the reserved ground camera),
or Escape to leave walking. Terrain and other vehicles are checked with
a swept head sphere; movement or excessive roll of the selected body
interrupts entry. Missing terrain coverage pauses the path. Entry is
only possible at an available front or rear entrance sector of a stopped
vehicle. Side approaches and missing entrance rigs cannot bypass the animation.

A click from the rear approach sector of the revised model aligns the
camera outside the rear hatch sweep, lifts the upper window, lowers the
cable-supported gate and unfolds the ladder. The camera climbs the two
rungs, ducks under the raised window, steps onto the higher cargo floor
and crosses above the raised engine enclosure. The rear closes after the
player is clear and while the camera traverses the cabin. The final
movement around the front of the driver seat ends at the original cockpit
eye anchor. The rear rig has its own timing at the existing 2x boarding
rate; front previews and closing animations do not drive the rear hinges.
Assets without a complete split rear rig cannot be boarded from the rear.

A click while seated first attempts the front exit of a SHERP.
If its staging ground, walking capsule, lower ladder corridor, nearby
vehicle clearance, or full camera path fails the preflight, the same
click tries the rear entrance instead. Both routes require their
complete articulated rigs. If neither validates, the player remains
seated with brakes applied and no capsule reservation. Physics reserves a real
character at that position, keeps the selected vehicle occupied
and parked, and opens the entrance fully before leaving the seat.
During opening, the camera turns immediately toward the offset front
hatch instead of returning to a straight-ahead driving view.
The eye travels down the same C2-continuous corridor in reverse,
looking toward the doorway and down the treads, then turning smoothly
to a horizontal heading diagonally toward the SHERP (135 degrees from
its forward direction). As soon as the eye reaches the reserved
grounded character, occupancy is released and walking resumes with no
capsule teleport or camera cut. The nominal closed-door exit takes
3.5 seconds until control returns. The fully open entrance then closes
independently over another 1.525 seconds at the scripted 2x rate,
without blocking walking or looking.

The rear exit reverses the established rear boarding corridor. The
camera immediately turns and leaves the seat while the rear hatch opens
in parallel with traversal of the raised engine cover. The ladder is
fully deployed before the camera reaches the opening. The player descends
and finishes diagonally facing the SHERP. From a closed or partly open
hatch it takes 3.60 seconds until handoff, then the correct rear
rig closes independently over 1.325 seconds. The front rig is not opened
by a rear exit. From the exterior chase view
there is an explicit cut into the cockpit before the sequence starts.

A click cancels while exiting, removing the reserved capsule and
returning to the cockpit; an interrupted entrance closes from its
last published state, with driving demand held at zero until it
closes. Missing coverage pauses the path. Unsafe or displaced
landings and moving chassis abort rather than forcing an exit.
If an obstacle appears after an exit has started, the existing sweep
checks abort to the seated state; a subsequent click reevaluates both
entrances. No instant side dismount is available.

The authored path is visually aligned to the SHERP asset; it is not an
animated full-body character, and the moving entrance parts do not yet
have articulated collision shapes. The standalone
`aowis-render-globe-vehicle-boarding` test covers front/rear sector classification, front-first fallback,
blocked lower ladder corridors, body-space transforms, camera continuity, door timing,
preview handoff and endpoint, and the reversible exit corridor,
opening/departure order, parallel rear deployment, hatch-facing exit, rear-sector selection,
rear boarding and exiting with independent closure. The terrain physics integration
regression exercises exit cancellation, retry, final heading and immediate
walking after release of the grounded character, as well as side-entry rejection, blocked-front rear exit, both-exits-blocked rejection, rear boarding
cancellation and cockpit handoff.

### Expedition motorcycle

The same walk-mode vehicle menu spawns the motorcycle. Stable placement IDs,
terrain coverage and Earth-fixed body snapshots are shared with the SHERP, but
the motorcycle uses Jolt's MotorcycleController rather than the virtual
skid-steer driver. Its two GLB axle pivots determine wheel positions and tire
dimensions. Its tire casts are fully rounded across their width; square edges
would push a leaning bike upright.

`MotorbikeRider` turns the keys into gradual movements on the fixed step and
replaces Jolt's lean spring and lean steering limit. It chooses a lean of up
to 35 degrees (20 while braking), moves the bike there within about a second
by balancing it over the tire contact line, and lets the front wheel follow
the real lean, so cornering and gravity stay in equilibrium. This balancing is
an external torque and side force, like Jolt's own lean controller. At walking
pace the handlebar follows the keys directly. Forward accelerates, limiting
sustained wheelspin; backward brakes (less while leaning) and, held at
standstill, walks the bike backwards at 1 m/s. Releasing everything slows down
gently, also downhill, and holds. Without a steering key the rider keeps his
line. The speed governor is at about 80 km/h, with Shift at about 160 km/h
(`MotorbikeMaxMps`, `MotorbikeBoostMaxMps`), and Shift also gives the full
150 Nm instead of 80 %. When the front wheel lifts he eases off the throttle.
In the air the bike turns upright and along its flight, so it lands on its
wheels; a hard landing, from a drop of about 6 m, still throws him off. The
handbrake (see below) locks the rear wheel only.

From 12 m/s on, `MapGlobeEyePose::way_east_m` and `way_north_m` give the way of
the next 7 seconds, at most 350 m. The terrain along it is requested and its
bodies are built early, but the ride never waits for it: only the ground close
to the vehicle can do that.

A stopped bike can be mounted with a click
from either side. Dismount reserves a clear standing position on either side;
there is no SHERP door animation. Both chassis and tire proxy shapes block
the walking capsule.

It falls over when it is hit hard (a sudden change of speed of about 4 m/s, more
for a landing), leans beyond 56 degrees, or is pushed over its stand while
parked (28 degrees). Then the balancing and the engine are off and it tumbles
as a solid of frame, wheels, handlebar and luggage (`World::crashVehicle()`).
A click beside a lying bike puts it back on its wheels
(`World::raiseVehicle()`), the next one mounts it. `MapGlobeVehiclePlacement::fallen`
keeps the state while it is not simulated.

C selects the existing terrain-aware chase camera or a model-specific rider
eye. In chase view the player's figure rides the bike (see "The player's figure"). Wheel spin, front steering/fork travel
and rear suspension travel use current physics snapshots. The mass, torque,
speed limits and proxy dimensions are initial tuning values, not a validated
vehicle dynamics model.

The host packages `:/vehicles/motorbike.glb` and invokes `toggleVehicleDriving` for a click.
The `aowis-render-physics-motorbike` test exercises the Jolt rig and collision
with a mixed vehicle world; the terrain-physics integration test also covers
mounting, dismounting and when the seated figure shows.

### SHERP terrain shadows

In globe mode, nearby SHERP vehicles cast a translucent silhouette onto the
rendered terrain using the same northwest, 45-degree light direction as
hillshade and vehicle lighting. The opaque chassis, articulated entrance and wheel
meshes are rasterized into an optional 4096 × 2048 silhouette atlas
(1024 × 1024 per vehicle, 32 MiB RGBA8). Mobile and WebAssembly prefer
512 × 512 per vehicle; lower texture limits or resource allocation failures
can fall back to smaller cells. A weighted 25-tap filter samples the
silhouette in light space, widening with approximate down-light separation
and receiver pixel footprint. The filter stays within each atlas cell,
with no frame-varying dithering. The
terrain material samples that atlas in light space in its normal indexed
draw, like heatmap compositing. There is no separate terrain receiver mesh,
depth bias or coplanar depth test. The atlas and heatmap bakes execute before
the main terrain view. Shadows attenuate the hillshaded imagery, and the
engineering heatmap retains its independent colour and opacity on top.

Coordinates are derived from double-precision ECEF differences, then kept
local to a nearby caster in the GPU. The atlas supports the eight closest
vehicles within 250 m of the eye, with projection bounded to 24 m down-light
from each vehicle. Blended glass is omitted. This is a local projected
silhouette, not a fully depth-compared shadow map: it does not calculate
vehicle self-shadowing or shadows on other objects, and steep terrain
intersecting the caster may produce an approximation. The base terrain
remains available if the optional shadow material cannot initialize.
The vehicle renderer also applies linear glTF material factors correctly to
sRGB albedo, illuminates the result in linear light with a bright ambient
environment plus the hillshade-aligned sun, and compresses highlights
before sRGB encoding. The hydraulic model lighting, 2D minimap, collision
geometry and vehicle physics are unchanged.

The shadow material is an additional shader pair. Regenerate and commit
the embedded shader binaries using the standard native shader-tools build
(`-DAOWIS_BGFX_SHADER_TOOLS=ON`, target `aowis-bgfx-shaders`) when changing
its source or the vehicle model shader, as for the other globe shader families.

### SHERP chase-camera diagnostics

Start the desktop application with `AOWIS_BGFX_DEBUG=1` for the live bgfx text
overlay. While driving it shows the latest solver mode, collision coverage,
requested distance, target radial limit (requested sightline in seat fallback),
published eye distance and minimum
exterior clearance. Orbit angles are degrees above the horizontal; the
emergency yaw is the automatic offset, not the driver's input. In the
temporary seat fallback, the published distance intentionally lies inside the
exterior clearance envelope. Cockpit and waiting states have no radial solve.

The transition line identifies interpolation, arrival or the reason for a
direct cut (invalid exterior, vehicle clearance, occluded previous/intermediate
eye or blocked sweep). Unknown streamed terrain during the sweep is shown
separately. Radial and sweep casts, physics hits and retained height samples
(including unknown samples) refer to the latest solve, not the whole session.

For cumulative counts and solver CPU duration, set
`AOWIS_MAP_RENDER_DIAGNOSTICS=1`. The existing periodic JSON report includes
`globe_chase_*` keys: solve attempts, radial/sweep casts, hits, samples,
unknown samples, incomplete-coverage solves and waits, retracted/raised/
emergency/seat-fallback ticks, animated transitions, rejected-transition cuts
and sweeps rejected by unknown terrain. These are tick
counts, not distinct incidents. The debug overlay forces continuous redraws;
disable `AOWIS_BGFX_DEBUG` for performance measurements. No debug data changes
camera selection or persists with a project.

Regression checks for the geometry helpers and simulated surfaces run in
`aowis-render-globe-chase-stress`; the Jolt terrain and Qt terrain-physics tests
exercise cliff/ramp casts and live vehicle-camera diagnostic state. For manual
qualification, orbit and zoom beside a steep bank, drive across a slope,
reverse near an abrupt ridge, roll the vehicle, and interrupt terrain loading
while driving. Verify that exterior eye distance stays above its minimum,
the chase recovers when the obstruction clears, and C still selects cockpit.
An unsafe interpolation should report a cut, not movement through the terrain.
Missing collision/height data is not proof of a clear path; verify the
streaming cases again after native terrain arrives.

### Native window (`RenderTarget::NativeWindow`)

- Embed `nativeInputWindow()` in the toolkit (the GUI uses
  `QWidget::createWindowContainer()`); the view deletes it if no host ever
  reparented it. `setNativeWindowAcceptsFocus(false)` keeps keyboard focus
  on another receiver.
- Focus routing on a press (`mapViewFocusNavigationInput()`) may move the
  system focus between the top-level window and the embedded native window
  (Windows does, per click). The view ignores a focus or activation loss
  while a mouse button is held and focus stays inside the map's own
  top-level window, so such routing never cancels the drag the press
  started. A host should return early from its focus routing when the
  native window already has focus.
- Native handles come from `BgfxQtNativeSurface::capture()`;
  `setNativeSurfaceCapture()` replaces it for a toolkit that adapter lacks.
- Wrap planned reparenting (fullscreen and the like) in
  `suspendForNativeWindowChange()` / `resumeAfterNativeWindowChange()`, or
  better keep the window parented.
- WebAssembly: the page provides `window.aowisBgfxMap`, the bridge that
  positions the browser canvas over the host's area; the frame loop is the
  browser's animation frame.

### Host context (`RenderTarget::HostContext`)

For a host whose toolkit owns the graphics context and presents, such as
Qt Quick's OpenGL / OpenGL ES scene graph:

- Run Qt Quick's **basic** render loop (`QSG_RENDER_LOOP=basic`), so the
  render pass runs on the thread of the view, its model and repositories.
  On Linux desktop the context must be EGL (`QT_XCB_GL_INTEGRATION=xcb_egl`
  under X11).
- From `QQuickWindow::beforeRenderPassRecording`, inside
  `beginExternalCommands()` / `endExternalCommands()`, call
  `renderHostFrame({native_context, opengl_es})` with the current
  `EGLContext` (`QNativeInterface::QEGLContext`). bgfx is initialized in that
  context on the first frame, and each frame is flushed into the host's bound
  framebuffer (`bgfx::frame(BGFX_FRAME_FLUSH)`) without a swap.
- Call `releaseHostContext()` from `QQuickWindow::sceneGraphInvalidated`
  (context still current). The next frame initializes again.
- Call `QQuickWindow::update()` on `hostFrameRequested()`.
- The item's geometry is the view's size (`handleHostResized()`); every host
  frame redraws completely, since Qt Quick clears the framebuffer.

### Other 2D drawing: `BgfxCanvasView`

A host view that is not a map (the GUI's Projects graph) uses
`BgfxCanvasView` instead of calling bgfx. The host implements
`BgfxCanvasViewHost`: visibility, logical size, antialiasing samples,
embedding or hiding the native `window()`, input, and `buildCanvas()`, which
fills a shape canvas and a text canvas in logical pixels. It calls `show()`,
`hide()` and `requestRedraw()`.

The canvas starts the device when it is the first visible surface, through
the same `BgfxWindowDevice::start()` as the map, and otherwise attaches a
secondary swapchain. Hiding it releases everything, including an owned
device. When the GPU path is not usable, `unavailable()` is true and the host
draws its own fallback.

### Tiles and terrain from aowis-server-map

```cpp
MapServerRestConfiguration server;
server.base_url = QUrl("https://maps.example.org:8443");
server.api_key = key;                       // optional
MapProviderCatalog catalog;                 // MapModel's MapImageryProviderDirectory
catalog.setServer(server);
catalog.setFallbackStore(fallbacks, save);  // QHash<provider, fallback>; save persists a choice
MapServerTransport transport;
transport.create = [server](QObject *parent) -> InterfaceServerMap * {
    return new InterfaceServerMapREST(server, parent);
};
MapTileRepository tiles(transport);
MapTerrainRepository terrain(transport);
catalog.refresh();                          // GET /map/v1/providers
```

`MapProviderCatalog::refresh()` reports an error while no server is
configured. A host recreates the repositories when the server changes.

## GPU lifecycle rules

- **One `BgfxDeviceManager` and bgfx runtime per process.** Additional views
  register as clients before they acquire GPU resources, view IDs or
  targets.
- **The frame coordinator** hands out process-global, generation-scoped view
  IDs. Native windows: it submits all clients before one `bgfx::frame()`.
  Host context: `flush()` submits without presenting.
- **Retire before destroying.** Clients, GPU pools, view IDs and swapchains
  are retired before their surface or the device goes away. A stale device
  generation invalidates handles and view IDs.
- `BgfxNativeSurface` is toolkit-neutral. A secondary target resizes on its
  own; an ordinary secondary resize never resets the whole device.
- **D24S8 depth** for 3D targets. Without depth, terrain skirts overdraw
  nearby ground; the skirts themselves are still needed for seams.
- Keep the embedded shader paths `:/aowis/map/bgfx/<family>/<shader>.bin`
  stable. `AOWIS_BGFX_SHADER_TOOLS=ON` regenerates shaders; it is never a
  build prerequisite.

## Verification

1. In Render: `./compile_linux_tests.sh` (build first, then CTest).
2. In the host: its build-gated tests, e.g. the GUI's
   `./compile_linux_tests.sh` with `tools/verify_render_checkout.sh`, or
   Mobile's `./compile_linux.sh --tests`.
3. On real GPUs: 2D/3D switching, terrain LOD and skirts, wireframe and polar
   caps, X-Ray, models, sky, heatmap, tile replacement after a provider
   switch, device teardown and recreation, resize, focus loss.
4. Qualify WebAssembly and Android separately: passing Linux tests says
   nothing about their GPU and lifecycle behaviour (Android: background and
   resume, scene-graph invalidation).

### Live localization and right-to-left HUD

`MapBgfxMapViewHost::mapViewLayoutDirection()` returns the current host
layout direction; the default remains left-to-right for existing HUD-free
hosts. Qt Widgets hosts should return their widget's `layoutDirection()`.
`handleHostChange(QEvent::LanguageChange)` refreshes HUD text and asks the
application to refresh its own legend/slider strings. A subsequent
`LayoutDirectionChange` reanchors HUD panels without rebuilding the map or
closing a legend popup. The map projection, GPS/terrain positions, navigation
axes, compass heading, and color-ramp value progression never mirror.

The GUI uses `GuiLanguage` for the `aowis_gui_*` and `aowis_render_*`
translator resources; the Render library does not own or install translators.
Use `aowis-render-bgfx-hud` to verify both live translation and RTL hitbox
placement headlessly. Native/WASM screenshots and Arabic font shaping still
need end-to-end acceptance on their actual Qt kits.

### Buggies

The walk-mode chooser offers two buggies, `MapGlobeVehicleKind::Buggy`
(stable value 2) and `DesertBuggy` (3). They share the driver, tuning and
boarding and differ in their models and collision boxes.
The host supplies `:/vehicles/buggy.glb` and
`:/vehicles/buggy-preview.png`, and the same two with the prefix
`desert-buggy`. The models use the same metre-scale GLB frame as SHERP and
the four named wheel nodes. `mapGlobeBuggyWheelRig()` measures each tire and
pivot and picks the boxes by the axle positions; it uses a low compound rigid
chassis with cage, nose and rack boxes that leave the sides open, four
character-only wheel proxies, and Jolt's `WheeledVehicleController`
with front-wheel steering and rear differential drive. The shared
physics world still uses the existing SHERP and motorcycle controllers
for those respective placement kinds. Suspension travel, engine torque,
mass, braking and steering limits are provisional initial tuning values.

A click boards a stopped buggy from either side or safely dismounts it.
Camera C switches between the left-seat driver eye and the shared chase
camera, which shows the player's figure at the wheel.
Steering and suspension motion apply to the wheels and their shadows.
The springs are soft (about 1 Hz, lightly damped, 17 cm up and 25 cm down
from the ride height), so the body leans up to 9 degrees in fast curves,
dives when braking and sways once before it settles. `buggySpring()` derives
each spring from the weight it carries, so every wheel rests exactly at its
position in the model.

`BuggyDriver` turns the front wheels as far as the tyres can use at the
current speed, about 0.75 g of cornering. The buggies' tyres share one grip
between both directions, so power at low speed or the handbrake break the
tail loose. The driver steers into the slide and eases off before a spin: with
throttle and direction held the buggy keeps drifting at 20 to 30 degrees, and
it straightens within about a second when the direction key is released.

A model can let its suspension move along: nodes named
`suspension_<wheel>_<part>` follow their wheel with everything below them;
the wheel is FL, FR, RL or RR, on a motorcycle F or R. The node's origin is
the point that stays with the frame, a child `<name>_follow` marks the point
that moves like the wheel, and points between move in proportion; without
that child the whole part moves with the wheel. Both buggies and the
motorcycle (swingarm, drive hub, shock) provide such parts.

As with other vehicles the host uses its configured movement keys; forward is throttle, backward brakes before selecting
reverse, left/right steer and Shift allows a higher governed speed.
Leaving a rolling buggy keeps its brakes applied until it stands.
`MapGlobeDesertBuggyEye` is `EYE` in `desert_buggy_layout.py` in the GUI's
`tools/vehicle-models`.
The isolated `aowis-render-buggy-driver` test covers input transitions;
`aowis-render-physics-buggy` covers the Jolt rig on flat ground.

### Handbrake and crosshair

`MapGlobeWalking::setHandbrake()` pulls the handbrake of the occupied
vehicle; the host calls it before each `advanceWalking()` step with the state
of its key (Space in the GUI) and releases it on focus loss. It has no effect
on foot. The throttle closes while it is pulled. Buggy and motorcycle brake
their rear wheels only, so the buggy can swing its tail around; the SHERP has
no separate handbrake and applies the brakes of both sides.
`aowis-render-physics-handbrake` checks all vehicles.

A vehicle nobody sits in has its handbrake on, from the moment it is placed
(`World::parkVehicle()`). Its wheels then hold it by static friction, which the
tyre models lack, on slopes of up to about 40 degrees until somebody drives it.
`aowis-render-globe-vehicle-slope` places, enters and leaves all vehicles on
hillsides.

The HUD hides the centre crosshair in the chase camera
(`MapBgfxHud::setChaseCamera()`), because there it only covers the vehicle.
It stays in the driver's view, on foot and in the other modes.

"""Orbit camera and offscreen OpenGL rendering for live driving and replays."""

import math

import moderngl as gl
import numpy as np

from assets3d import FIELD, ROBOT, load
from game import PIECES, PIVOTS, REST, START, TRAY
from intake import LIP, PIVOT, RADIUS, ROLLER, outlines

VERTEX = """
#version 330
uniform mat4 camera, model, light;
in vec3 position, color;
out vec3 world, albedo, shadowCoord;
void main() {
    vec4 p = model * vec4(position, 1);
    gl_Position = camera * p;
    world = p.xyz;
    albedo = color;
    shadowCoord = (light * p).xyz * .5 + .5;
}
"""
FRAGMENT = """
#version 330
in vec3 world, albedo, shadowCoord;
uniform sampler2DShadow depthMap;
uniform vec3 eye, sun;
out vec4 frag;
void main() {
    vec3 n = normalize(cross(dFdx(world), dFdy(world)));
    vec3 v = normalize(eye - world);
    if (dot(n,v) < 0.) n = -n;
    float diffuse = max(dot(n, sun), 0.);
    float lit = 0.;
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++)
        lit += texture(depthMap, shadowCoord + vec3(vec2(i,j)/2048., -.00055))/9.;
    float spec = pow(max(dot(normalize(v+sun), n),0.),32.);
    vec3 ambient = mix(vec3(.18,.20,.24), vec3(.48,.55,.66), n.z*.5+.5);
    vec3 paint = albedo;
    if (paint.b > .9 && paint.r < .01) paint = vec3(.018,.092,.73);
    if (paint.r > .9 && paint.b < .01) paint = vec3(.8,.022,.036);
    vec3 rgb = paint*(ambient + vec3(.72,.68,.61)*lit*diffuse) + .16*spec*lit;
    frag = vec4(pow(max(rgb*.91,vec3(0)), vec3(.4545)), 1.);
}
"""


def unit(v):
    return v / np.linalg.norm(v)


def look_at(eye, target):
    back = unit(eye - target)
    side = unit(np.cross([0, 0, 1], back))
    view = np.eye(4)
    view[:3, :3] = [side, np.cross(back, side), back]
    view[:3, 3] = -view[:3, :3] @ eye
    return view


def pose(x, y, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1]])


def box(x, y, w, h, z, height, color):
    corners = np.array(
        [
            [x + u * w / 2, y + v * h / 2, k]
            for k in (z, z + height)
            for u, v in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
    )
    quads = [[0, 1, 2, 3], [4, 5, 6, 7]] + [
        [i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4] for i in range(4)
    ]
    points = corners[np.asarray(quads)[:, [0, 1, 2, 2, 3, 0]].ravel()]
    return np.column_stack((points, np.broadcast_to(color, points.shape)))


def simple_field(meta):
    tiles = [
        box(i * 24 + 12, j * 24 + 12, 23.94, 23.94, -1, 1, [0.19, 0.22, 0.25])
        for i in range(6)
        for j in range(6)
    ]
    for name, bounds in meta["boxes"].items():
        if name in ("hive", "opposite"):
            tiles.append(box(72, bounds[1], 5, 6, 0, 44, [0.3, 0.32, 0.35]))
            continue
        if "flower" in name:
            x, y = bounds[:2]
            for dx in (-1.725, 1.725):
                for dy in (-1.725, 1.725):
                    tiles.append(box(x + dx, y + dy, 1, 1, 0, 21.2, [0.32, 0.6, 0.14]))
            continue
        height = 10
        tiles.append(box(*bounds, 0, height, [0.19, 0.32, 0.46]))
    return np.concatenate(tiles)


class Camera:
    def __init__(self):
        self.preset("follow")

    def preset(self, mode):
        self.mode = mode
        self.yaw, self.pitch, self.distance = {
            "intake": (1.8, 0.44, 32),
            "shot": (1.85, 0.17, 91),
            "hive": (2.45, 0.95, 82),
            "field": (-1.57, 1.10, 226),
            "follow": (-2.22, 0.62, 57),
            "chase": (math.pi, 0.48, 50),
        }[mode]

    def orbit(self, dx, dy):
        self.yaw -= dx * 0.008
        self.pitch = np.clip(self.pitch + dy * 0.008, 0.10, 1.55)

    def zoom(self, ticks):
        self.distance = np.clip(self.distance * 0.88**ticks, 22, 350)

    def transform(self, x, y, heading, aspect):
        target = np.array([72, 72, 6] if self.mode == "field" else [x, y, 5])
        if self.mode == "hive":
            target = np.array([72, 72, 44])
        if self.mode == "shot":
            target = np.array([x + 24 * math.cos(heading), y + 24 * math.sin(heading), 33])
        if self.mode == "intake":
            target = np.array([x - 8 * math.cos(heading), y - 8 * math.sin(heading), 5])
        a = self.yaw + (heading if self.mode in ("chase", "shot", "intake") else 0)
        r = math.cos(self.pitch)
        eye = target + self.distance * np.array(
            [r * math.cos(a), r * math.sin(a), math.sin(self.pitch)]
        )
        near, far = 1.0, 620.0
        f = 1 / math.tan(math.radians(24))
        projection = np.array(
            [
                [f / aspect, 0, 0, 0],
                [0, f, 0, 0],
                [0, 0, -(far + near) / (far - near), -2 * far * near / (far - near)],
                [0, 0, -1, 0],
            ]
        )
        return eye, projection @ look_at(eye, target)


def wheel_step(before, after, centres):
    """Mecanum no-slip approximation, integrated from measured body motion."""
    dx, dy, da = np.subtract(after[1:4], before[1:4])
    angle = before[3] + da / 2
    c, s = math.cos(angle), math.sin(angle)
    forward, left = c * dx + s * dy, -s * dx + c * dy
    x, y = centres[:, 0], centres[:, 1]
    # Front left and back right rollers have the same handedness.
    return (forward - y * da - np.sign(x * y) * (left + x * da)) / (52 / 25.4)


def axle(centre, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = centre
    return np.array([[c, 0, s, x], [0, 1, 0, y], [-s, 0, c, z], [0, 0, 0, 1]])


def simple_game():
    red, blue, gold = [0.85, 0.07, 0.06], [0.04, 0.26, 0.92], [1, 0.75, 0.03]
    meshes = {}
    for key, color in (("red", red), ("blue", blue)):
        meshes[key] = np.vstack(
            [
                box(sign * x, y, 2 * hx, 2 * hy, z - hz, 2 * hz, color)
                for sign in (-1, 1)
                for x, y, z, hx, hy, hz in TRAY
            ]
            + [box(0, 0, 20, 2, -1, 2, color)]
        )
    a, b = np.meshgrid(np.linspace(0, math.tau, 17), np.linspace(-math.pi / 2, math.pi / 2, 9))
    sphere = np.stack([np.cos(a) * np.cos(b), np.sin(a) * np.cos(b), np.sin(b)], axis=-1)
    grid = np.arange(a.size).reshape(a.shape)[:-1, :-1, None]
    vertices = sphere.reshape(-1, 3)[(grid + [0, 1, 18, 18, 17, 0]).ravel()]
    for kind, color in zip(PIECES, (gold, red, blue)):
        meshes[kind] = np.column_stack(
            [vertices * PIECES[kind][0] / 2, np.broadcast_to(color, vertices.shape)]
        )
    return meshes


def rotate_about(pivot, angle):
    return axle(pivot, angle) @ axle(-np.asarray(pivot), 0)


def intake_transforms(arm, ramp, spin):
    lift = rotate_about(PIVOT, arm)
    return lift, lift @ rotate_about(ROLLER, spin), rotate_about(PIVOT, ramp)


def simple_intake():
    steel, green = [0.52, 0.56, 0.62], [0.18, 0.74, 0.49]
    arm = np.vstack(
        [box(-8.55, y, 5.6, 0.3, 4.1, 0.65, steel) for y in (-4.7, 4.7)]
        + [box(-11.07, 0, 0.76, 9.45, 3.06, 1.94, steel)]
    )
    ramp = [box(LIP[0], LIP[1], 1.38, 14.88, LIP[2] - 0.245, 0.49, green)]
    for y in (-7.2, 7.2):
        link = box(-3.15, y, 6.3, 0.24, -0.18, 0.36, steel)
        transform = axle(PIVOT, -0.518)
        link[:, :3] = link[:, :3] @ transform[:3, :3].T + PIVOT
        ramp.append(link)
    bars = []
    for angle in np.arange(12) * math.pi / 6:
        bar = box(RADIUS - 0.21, 0, 0.42, 9.1, -0.25, 0.5, green)
        bar[:, :3] = bar[:, :3] @ axle(ROLLER, angle)[:3, :3].T + ROLLER
        bars.append(bar)
    return arm, np.vstack(bars), np.vstack(ramp)


class Scene:
    def __init__(self, meta, size=(648, 648)):
        self.camera = Camera()
        try:
            self.ctx = ctx = gl.create_standalone_context(require=330)
        except Exception as exc:
            raise RuntimeError("No standalone OpenGL 3.3 context") from exc
        ctx.enable(gl.DEPTH_TEST)
        self.resize(size)
        depth = ctx.depth_texture((2048, 2048))
        depth.repeat_x = depth.repeat_y = False
        self.shadow = ctx.framebuffer(depth_attachment=depth)
        self.main = ctx.program(vertex_shader=VERTEX, fragment_shader=FRAGMENT)
        self.cast = ctx.program(
            vertex_shader=VERTEX, fragment_shader="#version 330\nvoid main() {}"
        )
        sun = unit(np.array([-0.45, -0.6, 1.0]))
        target = np.array([72.0, 72.0, 8.0])
        self.light = np.diag([1 / 141, 1 / 141, -1 / 165, 1]) @ look_at(target + sun * 160, target)
        self.light[2, 3] -= 160 / 165
        self.main["sun"].value = tuple(sun)
        self.main["light"].write(self.light.T.astype("f4").tobytes())
        self.main["depthMap"].value = 0
        self.meshes = []
        field, robot = load(FIELD), load(ROBOT)
        self.centres = None
        if meta.get("scenario") == "intake":
            self.camera.preset("intake")
        if meta.get("scenario") == "auto":
            self.camera.preset("field")
        if meta.get("scenario") == "shoot":
            self.camera.preset("shot")
        if meta.get("scenario") == "hive":
            self.camera.preset("hive")
            if meta.get("alliance") == "blue":
                self.camera.yaw += math.pi
        self.cad_field = field is not None
        parts = simple_game() if field is None else field
        field = simple_field(meta) if field is None else field["body"]
        self.frames = meta.get("game")
        pieces = (
            START
            if self.frames is not None or not self.cad_field
            else [(kind, p) for kind in PIECES for p in parts[kind + " starts"]]
        )
        self.initial = np.array([p for _, p in pieces])
        # A backing surface under the puzzle tiles and the driver-station tape.
        field = np.vstack([field, box(72, 72, 410, 410, -2.5, 1.88, [0.033, 0.05, 0.075])])
        self.mechanism = meta.get("mechanism")
        if robot is None:
            width, height = np.ptp(meta["hull"], axis=0)
            robot = np.vstack(
                [
                    box(0, 0, width, height, 0, 8, [0.02, 0.4, 0.39]),
                    box(width * 0.38, 0, 2, height, 8, 1, [0.9, 0.7, 0.1]),
                ]
            )
            bodies = [field, robot]
            if self.mechanism is not None:
                bodies.extend(simple_intake())
        else:
            self.centres = robot["centres"]
            self.spins = [np.zeros(len(self.centres))]
            bodies = [field, robot["body"], *(robot[f"wheel{i}"] for i in range(4))]
            for key in ("arm", "roller", "ramp"):
                bodies.append(robot.get(key, np.zeros((3, 6))))
        bodies.extend([parts["red"], parts["blue"], *(parts[k] for k in PIECES)])
        for data in bodies:
            vbo = ctx.buffer(np.asarray(data, dtype="f4"))
            self.meshes.append(
                (
                    ctx.vertex_array(self.cast, [(vbo, "3f 12x", "position")]),
                    ctx.vertex_array(self.main, [(vbo, "3f 3f", "position", "color")]),
                )
            )
        # Share a single GPU mesh among all balls of each type.
        templates = dict(zip(PIECES, self.meshes[-len(PIECES) :]))
        self.meshes[-len(PIECES) :] = [templates[k] for k, _ in pieces]
        self.lines = ctx.program(
            vertex_shader="""
            #version 330
            uniform mat4 camera;
            in vec3 position;
            void main(){gl_Position=camera * vec4(position,1);}
        """,
            fragment_shader="""
            #version 330
            uniform vec3 tint;
            out vec4 frag;
            void main(){frag=vec4(tint,1);}
        """,
        )
        self.line_buffer = ctx.buffer(reserve=4096 * 12, dynamic=True)
        self.vao = ctx.simple_vertex_array(self.lines, self.line_buffer, "position")
        self.meta = meta
        self.overlay = False

    def resize(self, size):
        if hasattr(self, "frame"):
            for target in (self.frame, self.resolve):
                for attachment in (*target.color_attachments, target.depth_attachment):
                    attachment.release()
                target.release()
        self.size = size
        self.frame = self.ctx.simple_framebuffer(size, components=4, samples=4)
        self.resolve = self.ctx.simple_framebuffer(size, components=4)

    def line(self, points, color):
        vertices = np.asarray(points, dtype="f4")
        if len(vertices) < 2:
            return
        if vertices.nbytes > self.line_buffer.size:
            self.line_buffer.orphan(vertices.nbytes)
        self.line_buffer.write(vertices)
        self.lines["tint"].value = color
        self.vao.render(gl.LINE_STRIP, vertices=len(vertices))

    def draw(self, rows, index):
        row = rows[index]
        x, y, a = row[1:4]
        eye, camera = self.camera.transform(x, y, a, self.size[0] / self.size[1])
        bodies = [np.eye(4), pose(x, y, a)]
        if self.centres is not None:
            # Cache angles by sample so seeking backwards exactly restores wheel pose.
            while len(self.spins) <= index:
                j = len(self.spins)
                self.spins.append(self.spins[-1] + wheel_step(rows[j - 1], rows[j], self.centres))
            for centre, spin in zip(self.centres, self.spins[index]):
                bodies.append(bodies[1] @ axle(centre, spin))
        if self.mechanism is not None or self.centres is not None:
            angles = (0, 0, 0) if self.mechanism is None else self.mechanism[index]
            bodies.extend(bodies[1] @ local for local in intake_transforms(*angles))
        angles, positions = REST, self.initial
        if self.frames is not None:
            frame = self.frames[index]
            angles, positions = frame[:2], frame[3:].reshape(-1, 3)
        for i, pivot in enumerate(PIVOTS):
            if self.cad_field:
                bodies.append(axle(pivot, angles[i] - REST[i]) @ axle(-np.asarray(pivot), 0))
            else:
                bodies.append(axle(pivot, angles[i]))
        translations = np.tile(np.eye(4), (len(positions), 1, 1))
        translations[:, :3, 3] = positions
        bodies.extend(translations)
        self.main["eye"].value = tuple(eye)
        for i, (frame, program, view) in enumerate(
            ((self.shadow, self.cast, self.light), (self.frame, self.main, camera))
        ):
            frame.use()
            frame.clear(0.048, 0.077, 0.123, 1)
            if i:
                self.shadow.depth_attachment.use(0)
            program["camera"].write(view.T.astype("f4").tobytes())
            for mesh, model in zip(self.meshes, bodies):
                program["model"].write(model.T.astype("f4").tobytes())
                mesh[i].render()
        self.lines["camera"].write(camera.T.astype("f4").tobytes())
        if "zone" in self.meta:
            x0, x1, y0, y1 = self.meta["zone"]
            self.line(
                [(x0, y0, 0.3), (x1, y0, 0.3), (x1, y1, 0.3), (x0, y1, 0.3), (x0, y0, 0.3)],
                (0.2, 1, 0.81),
            )
        if self.meta.get("via"):
            self.line(
                [(rows[0][1], rows[0][2], 0.22)] + [(u, v, 0.22) for u, v, _ in self.meta["via"]],
                (1, 0.74, 0.2),
            )
        self.line([(r[1], r[2], 0.25) for r in rows[: index + 1 : 4]], (0.25, 0.95, 0.81))
        hull = np.array([[u, v, 0.3, 1] for u, v in self.meta["hull"] + [self.meta["hull"][0]]])
        self.line((hull @ bodies[1].T)[:, :3], (1, 0.2, 0.1) if row[-1] else (0.2, 1, 0.81))
        if self.meta["delay_ms"] or self.meta["odom_scale"] != 1:
            self.line((hull @ pose(*row[14:17]).T)[:, :3], (1, 0.74, 0.2))
        if self.overlay:
            self.ctx.disable(gl.DEPTH_TEST)
            if self.mechanism is not None:
                for outline in outlines(self.mechanism[index]):
                    points = np.array([[u, v, 0.4, 1] for u, v in outline + outline[:1]])
                    self.line((points @ bodies[1].T)[:, :3], (1, 0.75, 0.2))
            for name, (cx, cy, w, h) in self.meta["boxes"].items():
                color = (1, 0.25, 0.15) if name in row[-1].split(",") else (1, 0.76, 0.29)
                self.line(
                    [
                        (cx + i * w / 2, cy + j * h / 2, 0.5)
                        for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))
                    ],
                    color,
                )
            self.line((hull @ bodies[1].T)[:, :3], (1, 0.2, 0.1) if row[-1] else (0.2, 1, 0.81))
            self.ctx.enable(gl.DEPTH_TEST)
        self.ctx.copy_framebuffer(self.resolve, self.frame)
        return self.resolve.read(components=4)

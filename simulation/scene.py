"""Orbit camera and offscreen OpenGL rendering for live driving and replays."""

import itertools
import math

import moderngl as gl
import numpy as np

import launcher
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
vec3 displayRGB(vec3 c) {
    return mix(12.92*c, 1.055*pow(c, vec3(1./2.4))-.055, step(.0031308,c));
}

float visibility(float diffuse) {
    vec3 p = shadowCoord;
    p.z -= .00055 + .0007*(1.-diffuse);
    float total = 0.;
    for(int i=-1;i<=1;i++) for(int j=-1;j<=1;j++)
        total += texture(depthMap, p + vec3(vec2(i,j)*1.35/2048., 0.));
    return total/9.;
}

void main() {
    vec3 n = normalize(cross(dFdx(world), dFdy(world)));
    vec3 v = normalize(eye - world);
    vec2 offset = abs(world.xy - 72.);
    if (abs(world.z + .62) < .001) {
        // Fade the studio floor into the clear color at the horizon.
        float edge = max(offset.x, offset.y)-72.;
        frag = vec4(mix(vec3(.20,.25,.31), vec3(.048,.077,.123),
                        smoothstep(-12.,85.,edge)),1.);
        return;
    }
    vec3 base = albedo;
    if (abs(world.z) < .001 && n.z > .99 && max(offset.x,offset.y) < 72.) {
        // Anti-aliased 24-inch foam tile seams and a fine, world-locked grain.
        vec2 dist = abs(mod(world.xy+12.,24.)-12.);
        vec2 pixel = max(fwidth(world.xy),vec2(.001));
        vec2 seam = 1.-smoothstep(vec2(0.),pixel+.07,dist);
        vec3 hash = fract(floor(world.xyx*9.)*.1031);
        hash += dot(hash,hash.yzx+33.33);
        float grain = fract((hash.x+hash.y)*hash.z);
        base *= vec3(.76,.83,.92)*(1.-.21*max(seam.x,seam.y)
                + .055*(grain-.5)*(1.-smoothstep(.05,.21,max(pixel.x,pixel.y))));
    }
    float key = max(dot(n,sun),0.);
    float lit = visibility(key);
    float fill = max(dot(n,normalize(vec3(-.8,-.6,.25))),0.);
    float rim = pow(1.-max(dot(n,v),0.),3.);
    float gloss = pow(max(dot(normalize(v+sun),n),0.),36.);
    vec3 sky = mix(vec3(.20,.20,.22),vec3(.57,.62,.69),.5+.5*n.z);
    vec3 rgb = base*(sky + .32*fill + vec3(.76,.71,.64)*key*lit);
    rgb += .10*gloss*lit + vec3(.042,.055,.075)*rim*(.55+.45*n.z);
    // Soft shoulder for white panels in direct sunlight.
    vec3 high = max(rgb-.78,vec3(0.));
    rgb = min(rgb,vec3(.78)) + .22*high/(high+.22);
    frag = vec4(displayRGB(rgb),1.);
}
"""


# Both faces of each thin sheet contribute. Using one tint with varying
# opacity makes overlapping reflections independent of triangle draw order.
PLASTIC = """
#version 330
in vec3 world;
uniform vec3 eye;
out vec4 frag;
void main() {
    vec3 n = normalize(cross(dFdx(world), dFdy(world)));
    vec3 v = normalize(eye-world);
    float grazing = pow(1.-clamp(abs(dot(n,v)),0.,1.),5.);
    vec3 r = reflect(-v,n);
    // Broad ceiling reflection and narrow highlights from overhead lights.
    float sky = smoothstep(-.2,.8,r.z);
    float strip = 1.-smoothstep(.025,.085,abs(r.x+.32));
    float sheen = .032 + sky*(.045 + .21*strip);
    frag = vec4(.91,.96,1.,sheen + .52*grazing);
}
"""


# Sample opposite sides of each pixel so slopes cancel and crevices darken.
# Depth and offsets are in camera-space inches, independent of display scale.
SCREEN = """
#version 330
out vec2 uv;
void main() {
    uv = vec2((gl_VertexID << 1) & 2, gl_VertexID & 2);
    gl_Position = vec4(uv*2.-1., 0., 1.);
}
"""
CONTACT = """
#version 330
uniform sampler2D imageMap, cameraDepth;
uniform vec2 planes;
uniform float focal;
in vec2 uv;
out vec4 frag;
float distanceAt(vec2 p) {
    return planes.x*planes.y / mix(planes.y, planes.x, texture(cameraDepth,p).r);
}
float elevation(vec2 p, float z, float r) {
    float dz = z-distanceAt(p);
    return dz*inversesqrt(dz*dz+r*r)*(1.-smoothstep(1.5,5.,abs(dz)));
}
void main() {
    float z = distanceAt(uv);
    vec2 size = vec2(textureSize(cameraDepth,0));
    float scale = .5*size.y*focal/z;
    float occlusion = 0.;
    vec2 dir = vec2(1.,0.);
    for(int i=0; i<10; i++) {
        float r = .10 + .023*float(i*i);
        vec2 delta = round(dir*r*scale);
        float radius = max(length(delta)/scale,.01);
        vec2 stepUV = delta/size;
        float sum = elevation(uv+stepUV,z,radius)+elevation(uv-stepUV,z,radius);
        occlusion += max(0.,sum-.04);
        dir = mat2(.362,.932,-.932,.362)*dir;
    }
    frag = vec4(texture(imageMap,uv).rgb * (1.-.034*occlusion),1.);
}
"""


NEAR, FAR = 1.0, 620.0
FOCAL = 1 / math.tan(math.radians(24))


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
    def __init__(self, alliance="red"):
        self.alliance = alliance
        self.preset("follow")

    def preset(self, mode):
        self.mode = mode
        self.yaw, self.pitch, self.distance = {
            "feed": (-1.48, 0.14, 17.5),
            "intake": (1.8, 0.44, 32),
            "shot": (1.85 if self.alliance == "red" else 1.85 + math.pi, 0.17, 96),
            "hive": (2.45, 0.95, 82),
            "field": (-1.57, 1.10, 203),
            "follow": (-2.26, 0.64, 44),
            "chase": (math.pi, 0.62, 50),
        }[mode]

    def orbit(self, dx, dy):
        self.yaw -= dx * 0.008
        self.pitch = np.clip(self.pitch + dy * 0.008, 0.10, 1.55)

    def zoom(self, ticks):
        minimum = 8 if self.mode == "feed" else 22
        self.distance = np.clip(self.distance * 0.88**ticks, minimum, 350)

    def transform(self, x, y, heading, aspect):
        target = np.array([72, 67, 6] if self.mode == "field" else [x, y, 5])
        if self.mode == "hive":
            target = np.array([72, 72, 44])
        if self.mode == "feed":
            target = np.array([x + math.cos(heading), y + math.sin(heading), 7])
        if self.mode == "shot":
            target = np.array([x + 24 * math.cos(heading), y + 24 * math.sin(heading), 33])
        if self.mode == "intake":
            target = np.array([x - 5 * math.cos(heading), y - 5 * math.sin(heading), 5])
        a = self.yaw + (heading if self.mode in ("chase", "intake", "feed") else 0)
        r = math.cos(self.pitch)
        eye = target + self.distance * np.array(
            [r * math.cos(a), r * math.sin(a), math.sin(self.pitch)]
        )
        near, far = NEAR, FAR
        f = FOCAL
        projection = np.array(
            [
                [f / aspect, 0, 0, 0],
                [0, f, 0, 0],
                [0, 0, -(far + near) / (far - near), -2 * far * near / (far - near)],
                [0, 0, -1, 0],
            ]
        )
        return eye, projection @ look_at(eye, target)


def wheel_step(before, after, centres, cad_yaw=0):
    """Mecanum no-slip approximation, integrated from measured body motion."""
    dx, dy, da = np.subtract(after[1:4], before[1:4])
    angle = before[3] + da / 2 + cad_yaw
    c, s = math.cos(angle), math.sin(angle)
    forward, left = c * dx + s * dy, -s * dx + c * dy
    x, y = centres[:, 0], centres[:, 1]
    # Front left and back right rollers have the same handedness.
    return (forward - y * da - np.sign(x * y) * (left + x * da)) / (52 / 25.4)


def axle(centre, angle):
    c, s = math.cos(angle), math.sin(angle)
    x, y, z = centre
    return np.array([[c, 0, s, x], [0, 1, 0, y], [-s, 0, c, z], [0, 0, 0, 1]])


def feed_meshes():
    """Cutaway of the simulated contact surfaces, in controller coordinates."""
    steel = [0.16, 0.24, 0.33]
    fixed = [box(3.8, 0, 7.6, 3.1, 1.78, 0.3, steel), box(7.9, 0, 0.2, 3.1, 1.5, 3, steel)]
    for curve in (launcher.BEND, launcher.HOOD):
        for (x, z), (u, w) in itertools.pairwise(curve):
            link = box(0, 0, math.hypot(u - x, w - z) + 0.06, 0.26, -0.13, 0.26, steel)
            transform = axle(((x + u) / 2, 0, (z + w) / 2), math.atan2(z - w, u - x))
            link[:, :3] = link[:, :3] @ transform[:3, :3].T + transform[:3, 3]
            fixed.append(link)
    # Leave the near rail off so the entire ball path is visible.
    fixed.append(box(2, 1.54, 12, 0.2, 1, 10, [0.05, 0.08, 0.12]))
    yield np.vstack(fixed)
    yield box(-3.5, 0, 2.9, 2, 7.03, 0.24, [1, 0.15, 0.04])
    for j, (_, _, radius) in enumerate(launcher.WHEELS):
        # A bright stripe tracks each shaft. The belt patches overlap, so
        # stagger their visible end caps slightly to avoid coplanar faces.
        h = 1 + 0.003 * j
        color = (
            [0.9, 0.25, 0.03] if j == 0 else [0.035, 0.44, 0.4] if j <= 3 else [0.04, 0.18, 0.39]
        )
        ring = [(radius * math.cos(a), radius * math.sin(a)) for a in np.linspace(0, math.tau, 33)]
        vertices = []
        for (x, z), (u, w) in itertools.pairwise(ring):
            a, b, c, d = (x, -h, z), (x, h, z), (u, h, w), (u, -h, w)
            vertices.extend([a, b, c, c, d, a, (0, -h, 0), a, d, (0, h, 0), c, b])
        drum = np.column_stack((vertices, np.broadcast_to(color, (len(vertices), 3))))
        mark = box(radius * 0.46, 0, radius * 0.84, 2 * h + 0.018, -0.04, 0.08, [0.87, 0.91, 0.95])
        yield np.vstack((drum, mark))


def simple_game():
    red, blue, gold = [0.85, 0.07, 0.06], [0.04, 0.26, 0.92], [1, 0.75, 0.03]
    meshes = {}
    for key, color in (("red", red), ("blue", blue)):
        meshes[key + " skins"] = np.vstack(
            [
                box(sign * x, y, 2 * hx, 2 * hy, z - hz, 2 * hz, color)
                for sign in (-1, 1)
                for x, y, z, hx, hy, hz in TRAY
            ]
        )
        # Colored ribs at the ends of each clear tray.
        meshes[key] = np.vstack(
            [box(0, 0, 20, 2, -1, 2, color)]
            + [
                box(sign * x, end, 2 * hx, 0.45, z - hz, 2 * hz, color)
                for sign in (-1, 1)
                for end in (-10, 10)
                for x, _, z, hx, _, hz in TRAY[:3]
            ]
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
        self.camera = Camera(meta.get("alliance", "red"))
        self.cad_yaw = meta.get("cad_yaw", 0)
        try:
            self.ctx = ctx = gl.create_standalone_context(require=330)
        except Exception as exc:
            raise RuntimeError("No standalone OpenGL 3.3 context") from exc
        ctx.enable(gl.DEPTH_TEST)
        self.resize(size)
        contact = ctx.program(vertex_shader=SCREEN, fragment_shader=CONTACT)
        contact["imageMap"].value = 0
        contact["cameraDepth"].value = 1
        contact["planes"].value = (NEAR, FAR)
        contact["focal"].value = FOCAL
        self.contact = ctx.vertex_array(contact, [])
        depth = ctx.depth_texture((2048, 2048))
        depth.repeat_x = depth.repeat_y = False
        self.shadow = ctx.framebuffer(depth_attachment=depth)
        self.main = ctx.program(vertex_shader=VERTEX, fragment_shader=FRAGMENT)
        self.cast = ctx.program(
            vertex_shader=VERTEX, fragment_shader="#version 330\nvoid main() {}"
        )
        sun = unit(np.array([0.69, -0.32, 1.0]))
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
        field = np.vstack([field, box(72, 72, 1800, 1800, -2.5, 1.88, [0.033, 0.05, 0.075])])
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
        self.rotors = meta.get("rotors")
        self.feed_start = len(bodies)
        if self.rotors is not None:
            bodies.extend(feed_meshes())
        bodies.extend([parts["red"], parts["blue"], *(parts[k] for k in PIECES)])
        for data in bodies:
            vbo = ctx.buffer(np.asarray(data, dtype="f4"))
            self.meshes.append(
                (
                    ctx.vertex_array(self.cast, [(vbo, "3f 12x", "position")]),
                    ctx.vertex_array(self.main, [(vbo, "3f 3f", "position", "color")]),
                )
            )
        self.plastic = ctx.program(vertex_shader=VERTEX, fragment_shader=PLASTIC)
        self.skins = {}
        for i, key in enumerate(("red skins", "blue skins")):
            if key in parts:
                vbo = ctx.buffer(np.asarray(parts[key], dtype="f4"))
                self.skins[i] = ctx.vertex_array(self.plastic, [(vbo, "3f 12x", "position")])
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
            # ModernGL restores the bound framebuffer when creating a new one.
            self.shadow.use()
            for target in (self.frame, self.resolve, self.output):
                for attachment in (*target.color_attachments, target.depth_attachment):
                    if attachment is not None:
                        attachment.release()
                target.release()
        self.size = size
        self.frame = self.ctx.simple_framebuffer(size, components=4, samples=4)
        depth = self.ctx.depth_texture(size)
        depth.compare_func = ""
        depth.filter = (gl.NEAREST, gl.NEAREST)
        depth.repeat_x = depth.repeat_y = False
        self.resolve = self.ctx.framebuffer(self.ctx.texture(size, 4), depth)
        self.output = self.ctx.framebuffer(self.ctx.renderbuffer(size, 4))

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
        view_angle = a + self.cad_yaw if self.camera.mode == "intake" else a
        eye, camera = self.camera.transform(x, y, view_angle, self.size[0] / self.size[1])
        bodies = [np.eye(4), pose(x, y, a + self.cad_yaw)]
        if self.centres is not None:
            # Cache angles by sample so seeking backwards exactly restores wheel pose.
            while len(self.spins) <= index:
                j = len(self.spins)
                step = wheel_step(rows[j - 1], rows[j], self.centres, self.cad_yaw)
                self.spins.append(self.spins[-1] + step)
            for centre, spin in zip(self.centres, self.spins[index]):
                bodies.append(bodies[1] @ axle(centre, spin))
        if self.mechanism is not None or self.centres is not None:
            angles = (0, 0, 0) if self.mechanism is None else self.mechanism[index]
            bodies.extend(bodies[1] @ local for local in intake_transforms(*angles))
        angles, positions = REST, self.initial
        if self.frames is not None:
            frame = self.frames[index]
            angles, positions = frame[:2], frame[3:].reshape(-1, 3)
        cutaway = self.camera.mode == "feed" and self.rotors is not None
        if cutaway:
            robot = pose(x, y, a)
            gate = self.meta["outtake"][index][4]
            travel = (launcher.CLOSED - gate) / (launcher.CLOSED - launcher.OPEN)
            bodies.extend([robot, robot @ pose(-travel * launcher.STROKE / launcher.INCH, 0, 0)])
            for (u, z, _), spin in zip(launcher.WHEELS, self.rotors[index]):
                bodies.append(robot @ axle((u, 0, z), spin))
        elif self.rotors is not None:
            bodies.extend([None] * (2 + len(launcher.WHEELS)))
        hive_start = len(bodies)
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
            for j, (mesh, model) in enumerate(zip(self.meshes, bodies)):
                if 0 < j < hive_start and (j >= self.feed_start) != cutaway:
                    continue
                program["model"].write(model.T.astype("f4").tobytes())
                mesh[i].render()
        # Test against opaque pieces and ribs, leaving depth intact for contact shading.
        self.plastic["camera"].write(camera.T.astype("f4").tobytes())
        self.plastic["eye"].value = tuple(eye)
        self.frame.depth_mask = False
        self.ctx.enable(gl.BLEND)
        for i, skin in self.skins.items():
            self.plastic["model"].write(bodies[hive_start + i].T.astype("f4").tobytes())
            skin.render()
        self.ctx.disable(gl.BLEND)
        self.frame.depth_mask = True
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
            self.line((hull @ pose(*row[14:16], row[16] + self.cad_yaw).T)[:, :3], (1, 0.74, 0.2))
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
        self.output.use()
        self.resolve.color_attachments[0].use(0)
        self.resolve.depth_attachment.use(1)
        self.contact.render(vertices=3)
        return self.output.read(components=4)

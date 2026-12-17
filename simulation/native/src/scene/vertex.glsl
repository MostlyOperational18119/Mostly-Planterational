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

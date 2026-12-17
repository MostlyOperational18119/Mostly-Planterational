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

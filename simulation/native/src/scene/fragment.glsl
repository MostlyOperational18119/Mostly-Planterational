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

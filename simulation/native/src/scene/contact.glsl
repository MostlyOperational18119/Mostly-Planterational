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

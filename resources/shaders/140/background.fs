#version 140

uniform vec4 top_color;
uniform vec4 bottom_color;

in vec2 tex_coord;

out vec4 out_color;

void main()
{
    // GLCanvas3D supplies these neutral defaults in light and dark mode.
    // Keep explicit background choices and the out-of-bounds warning intact.
    bool studio = all(equal(bottom_color.rgb, vec3(0.906))) ||
                  all(equal(bottom_color.rgb, vec3(0.329, 0.329, 0.353)));
    if (studio && all(equal(bottom_color, top_color))) {
        float radius = length((tex_coord - vec2(0.48, 0.90)) / vec2(0.7354, 1.2728));
        vec3 color = mix(vec3(57, 143, 206), vec3(36, 100, 157), clamp(radius / 0.27, 0.0, 1.0));
        color = mix(color, vec3(28, 73, 120), clamp((radius - 0.27) / 0.30, 0.0, 1.0));
        color = mix(color, vec3(16, 43, 72), clamp((radius - 0.57) / 0.43, 0.0, 1.0));
        out_color = vec4(color / 255.0, bottom_color.a);
    } else {
        out_color = mix(bottom_color, top_color, tex_coord.y);
    }
}

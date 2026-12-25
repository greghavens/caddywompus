// Back-face utility: 1 where the opacity is non-zero, or where a back face is shaded while
// back-face culling is requested; 0 elsewhere.
void mx_backface_util(in bool backface_cullingbool, in float opacity, out vec3 result)
{
    bool culledBack = backface_cullingbool && !gl_FrontFacing;
    float v = (opacity != 0.0 || culledBack) ? 1.0 : 0.0;
    result = vec3(v);
}

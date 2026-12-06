#include "alg_quaternion.h"

int main(void)
{
    const Struct_Vec3_f32 angles = {{0}};
    return Quaternion_From_Euler(angles).Data[0] == 1.0f ? 0 : 1;
}

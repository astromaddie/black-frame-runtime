#!/usr/bin/env python3
"""Compile the production bounds function without requiring a Vulkan device."""
from pathlib import Path
import os
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
source = (ROOT / "src/nv2a_vk/nv2a_vk.c").read_text()
bounds = source[source.index("static int st_box("):source.index("\nstatic void st_rec_draw(")]
fixture = r'''
#include <stdint.h>
#include <math.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>
#define NV2A_RAW_ATTRS 16
typedef struct {
    unsigned vertex_count, attr_present, attr_direct, xform;
    const float *attrs;
    const float (*vp_consts)[4];
} Nv2aRawBatch;
typedef struct { unsigned w, h; } VkSurf;
static void attr_to_float4(const Nv2aRawBatch *b, int a, uint32_t v, float p[4])
{
    (void)a;
    memcpy(p, b->attrs + v * NV2A_RAW_ATTRS * 4, 16);
}
''' + bounds + r'''
int main(void)
{
    float a[2 * 16 * 4] = {0}, c[192][4] = {{0}}, box[4];
    int rows[4] = {-1,-1,-1,-1};
    Nv2aRawBatch b = {2,1,0,2,a,c};
    VkSurf s = {640,480};
    const float visible[] = {0.f, -0.f, 1e-7f, -1e-7f, 1e-6f, 1.f};
    const float rejected[] = {-1e-6f, -1.f, NAN, INFINITY, -INFINITY};
    a[0]=20; a[1]=20; a[64]=100; a[65]=40;
    for (unsigned i=0; i<sizeof visible/sizeof visible[0]; i++) {
        c[191][3]=visible[i];
        assert(st_box(&b,rows,191,&s,box));
        assert(fabsf(box[0]-(20.f/640*2-1))<1e-6f);
        assert(box[2]<0 && box[1]>-1 && box[3]<0);
    }
    for (unsigned i=0; i<sizeof rejected/sizeof rejected[0]; i++) {
        c[191][3]=rejected[i];
        assert(!st_box(&b,rows,191,&s,box));
    }
    c[191][3]=0; c[191][0]=10; c[191][1]=20;
    assert(st_box(&b,rows,191,&s,box));
    assert(fabsf(box[0]-(30.f/640*2-1))<1e-6f);
    c[191][0]=c[191][1]=0; a[0]=a[1]=0; a[64]=640; a[65]=480;
    assert(st_box(&b,rows,191,&s,box));
    assert(box[0]==-1 && box[1]==-1 && box[2]==1 && box[3]==1); /* keep fade */
    a[64]=NAN; assert(!st_box(&b,rows,191,&s,box)); a[64]=640;
    b.vertex_count=4097; assert(!st_box(&b,rows,191,&s,box));
    puts("production HUD bounds: shader small-w clamp, offsets, full-screen and invalid cases passed");
    return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="black-hud-bounds-") as tmp:
    src = Path(tmp) / "bounds.c"
    exe = Path(tmp) / "bounds"
    src.write_text(fixture)
    subprocess.run([os.environ.get("CC", "cc"), "-std=c11", "-Wall", "-Wextra",
                    "-Werror", str(src), "-lm", "-o", str(exe)], check=True)
    subprocess.run([str(exe)], check=True)

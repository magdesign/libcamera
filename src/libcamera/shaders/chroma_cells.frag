/* SPDX-License-Identifier: LGPL-2.1-or-later */
/*
 * chroma_cells.frag - Colour of each 2x2 cell of a packed raw Bayer image
 *
 * Renders one texel per Bayer cell: the red, mean green and blue pixels after
 * black level, lens shading and white balance correction, square root
 * encoded so that 8 bits keep the precision of dark colours. The debayering
 * shader samples it with bilinear filtering to smooth the chroma noise.
 */

#ifdef GL_ES
precision highp float;
#endif

#if defined(RAW10P)
#define BPP		1.25
#elif defined(RAW12P)
#define BPP		1.5
#else
#error Invalid raw format
#endif

/*
 * The least significant bits of a group of GROUP pixels follow its most
 * significant bytes in one extra byte, LSB_BITS per pixel, first pixel in
 * the lowest bits.
 */
#if defined(RAW10P)
#define GROUP		4.0
#define LSB_BITS	2.0
#elif defined(RAW12P)
#define GROUP		2.0
#define LSB_BITS	4.0
#endif

varying vec2 textureOut;

uniform vec2 tex_size;
uniform vec2 tex_step;
uniform vec2 tex_bayer_first_red;
uniform sampler2D tex_y;
uniform vec3 awb;
uniform vec3 blacklevel;

#if defined(APPLY_LSC)
uniform sampler2D lsc_tex;
#endif

/*
 * Value of the packed pixel at (x, y) with all its bits. Most significant
 * byte / 255 plus the low bits on the same scale keeps the 8 bit black level
 * exact (RAW10 code 64 = 16 / 255) and white within 0.3% of 1.0, where the
 * colour pipeline clips anyway. Reading only the most significant byte
 * truncated every pixel and darkened shadows by 1.5 RAW10 codes on average.
 */
float packed_value(float x, float y)
{
	float msb = texture2D(tex_y, vec2(floor(BPP * x + 0.02), y) * tex_step).r;
	float group = floor(x / GROUP);
	float lsb_x = floor(group * GROUP * BPP + 0.02) + GROUP;
	float lsb = floor(texture2D(tex_y, vec2(lsb_x, y) * tex_step).r * 255.0 + 0.5);
	float scale = exp2(LSB_BITS);
	float bits = mod(floor(lsb / exp2(LSB_BITS * (x - group * GROUP))), scale);
	return msb + bits / (255.0 * scale);
}

float fetch(vec2 p)
{
	return packed_value(p.x, p.y);
}

void main(void)
{
	/* The red pixel of the cell, at even distance from the first red */
	vec2 o = 2.0 * floor(textureOut * tex_size / 2.0) +
		 mod(tex_bayer_first_red, 2.0);
	o = min(o, tex_size - vec2(2.0));

	vec3 rgb = vec3(fetch(o),
			0.5 * (fetch(o + vec2(1.0, 0.0)) + fetch(o + vec2(0.0, 1.0))),
			fetch(o + vec2(1.0, 1.0)));

	rgb = (rgb - blacklevel) / (1.0 - blacklevel);
#if defined(APPLY_LSC)
	rgb = rgb * (texture2D(lsc_tex, textureOut).rgb * 4.0);
#endif
	rgb = clamp(rgb * awb, vec3(0.0), vec3(1.0));

	gl_FragColor = vec4(sqrt(rgb), 1.0);
}

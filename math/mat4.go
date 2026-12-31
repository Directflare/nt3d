// Copyright (c) 2026 Neomantra Corp.

package nt3dmath

import "math"

// mat4 is a column-major 4×4 matrix. Projection uses WebGPU depth range [0, 1].
type mat4[F Float] [16]F

// Identity returns the identity matrix.
func identity[F Float]() mat4[F] {
	return mat4[F]{
		1.0, 0.0, 0.0, 0.0,
		0.0, 1.0, 0.0, 0.0,
		0.0, 0.0, 1.0, 0.0,
		0.0, 0.0, 0.0, 1.0}

}

// Mul returns a * b without changing either matrix. When transforming a point,
// the resulting matrix applies b first, then a.
func (a mat4[F]) Mul(b mat4[F]) (m mat4[F]) {
	// SIMD on its way....
	for c := range 4 {
		for r := range 4 {
			m[c*4+r] = a[r]*b[c*4] +
				a[4+r]*b[c*4+1] +
				a[8+r]*b[c*4+2] +
				a[12+r]*b[c*4+3]
		}
	}
	return m
}

// Transform multiplies m by the position (p.X, p.Y, p.Z, 1).
// It returns homogeneous coordinates without dividing by w.
func (m mat4[F]) Transform(p vec3[F]) (x, y, z, w F) {
	x = m[0]*p.X + m[4]*p.Y + m[8]*p.Z + m[12]
	y = m[1]*p.X + m[5]*p.Y + m[9]*p.Z + m[13]
	z = m[2]*p.X + m[6]*p.Y + m[10]*p.Z + m[14]
	w = m[3]*p.X + m[7]*p.Y + m[11]*p.Z + m[15]
	return x, y, z, w
}

// Project maps p to a viewport of width w and height h, with Y increasing down.
// ok reports whether p is inside the clip volume, with depth z in [0, 1].
// If the homogeneous w is nonpositive, it returns zeros and false.
func (m mat4[F]) Project(p vec3[F], w, h int) (x, y, z F, ok bool) {
	a, b, c, d := m.Transform(p)
	if d <= 0 {
		return 0, 0, 0, false
	}
	a /= d
	b /= d
	c /= d
	x = (a + 1) * F(w) * .5
	y = (1 - b) * F(h) * .5
	z = c
	ok = a >= -1 && a <= 1 && b >= -1 && b <= 1 && c >= 0 && c <= 1
	return x, y, z, ok
}

// D returns m in float64.
func (m mat4[F]) f32_Mat4() (out mat4[f32]) {
	for k := range m {
		out[k] = f32(m[k])
	}
	return out
}

// mat4 returns a rounded to float32.
func (a mat4[F]) f64_Mat4() (out mat4[f64]) {
	for k := range a {
		out[k] = f64(a[k])
	}
	return out
}

// IsFinite reports whether every element of a is a finite number.
func (a mat4[F]) IsFinite() bool {
	for _, v := range a {
		if math.IsNaN(f64(v)) || math.IsInf(f64(v), 0) {
			return false
		}
	}
	return true
}

// TRSd composes a float64 transform from a translation, a rotation, and a
// scale, applied to a point in the order scale, rotation, translation. A
// rotation that is not zero is normalized first.
func TRS[F Float](t vec3[F], q quat[F], s vec3[F]) mat4[F] {
	x, y, z, w := q.X, q.Y, q.Z, q.W
	if l := F(math.Sqrt(f64(x*x + y*y + z*z + w*w))); l > 0 {
		x, y, z, w = x/l, y/l, z/l, w/l
	}
	r := mat4[F]{
		1 - 2*(y*y+z*z), 2 * (x*y + z*w), 2 * (x*z - y*w), 0,
		2 * (x*y - z*w), 1 - 2*(x*x+z*z), 2 * (y*z + x*w), 0,
		2 * (x*z + y*w), 2 * (y*z - x*w), 1 - 2*(x*x+y*y), 0,
		0, 0, 0, 1,
	}
	scale := [3]F{s.X, s.Y, s.Z}
	for c := range 3 {
		for k := range 3 {
			r[c*4+k] *= scale[c]
		}
	}
	r[12], r[13], r[14] = t.X, t.Y, t.Z
	return r
}

// Rotation returns the rotation of m's linear part, whatever positive scale
// its axes carry.
func (m mat4[F]) Rotation() quat[F] {
	for k := range 3 {
		l := F(math.Sqrt(f64(m[k*4]*m[k*4] + m[k*4+1]*m[k*4+1] + m[k*4+2]*m[k*4+2])))
		for j := range 3 {
			m[k*4+j] /= l
		}
	}
	var q [4]F
	tr := m[0] + m[5] + m[10]
	if tr > 0 {
		s := F(math.Sqrt(f64(tr+1))) * 2
		q = [4]F{(m[6] - m[9]) / s, (m[8] - m[2]) / s, (m[1] - m[4]) / s, s / 4}
	} else {
		i := 0
		if m[5] > m[0] {
			i = 1
		}
		if m[10] > m[i*5] {
			i = 2
		}
		j, k := (i+1)%3, (i+2)%3
		s := F(math.Sqrt(f64(1+m[i*5]-m[j*5]-m[k*5]))) * 2
		q[i] = s / 4
		q[j] = (m[j*4+i] + m[i*4+j]) / s
		q[k] = (m[k*4+i] + m[i*4+k]) / s
		q[3] = (m[j*4+k] - m[k*4+j]) / s
	}
	return quat[F]{q[0], q[1], q[2], q[3]}.Normalize()
}

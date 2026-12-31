// Copyright (c) 2026 Neomantra Corp.

package nt3dmath

import "math"

// Translation returns a 4x4 translation matrix for v.
func Translation[F Float](v vec3[F]) mat4[F] {
	m := identity[F]()
	m[12], m[13], m[14] = v.X, v.Y, v.Z
	return m
}

// Scaling returns a 4x4 diagonal scale matrix for v.
func Scaling[F Float](v vec3[F]) mat4[F] {
	m := identity[F]()
	m[0], m[5], m[10] = v.X, v.Y, v.Z
	return m
}

// RotationX rotates counterclockwise about X, in radians.
func RotationX[F Float](radians float64) mat4[F] {
	m := identity[F]()
	c, s := F(math.Cos(radians)), F(math.Sin(radians))
	m[5], m[6], m[9], m[10] = c, s, -s, c
	return m
}

// RotationY rotates counterclockwise about Y, in radians.
func RotationY[F Float](radians float64) mat4[F] {
	m := identity[F]()
	c, s := F(math.Cos(radians)), F(math.Sin(radians))
	m[0], m[2], m[8], m[10] = c, -s, s, c
	return m
}

// RotationZ rotates counterclockwise about Z, in radians.
func RotationZ[F Float](radians float64) mat4[F] {
	m := identity[F]()
	c, s := F(math.Cos(radians)), F(math.Sin(radians))
	m[0], m[1], m[4], m[5] = c, s, -s, c
	return m
}

// Point transforms a 3D position p by m (w = 1), discarding the output w.
func (m mat4[F]) Point(p vec3[F]) vec3[F] { x, y, z, _ := m.Transform(p); return vec3[F]{x, y, z} }

// Direction transforms a 3D direction vector v by m's upper-left 3x3 block (w = 0).
func (m mat4[F]) Direction(v vec3[F]) vec3[F] {
	return vec3[F]{m[0]*v.X + m[4]*v.Y + m[8]*v.Z, m[1]*v.X + m[5]*v.Y + m[9]*v.Z, m[2]*v.X + m[6]*v.Y + m[10]*v.Z}
}

// Transpose returns the transpose of m.
func (m mat4[F]) Transpose() (out mat4[F]) {
	for i := range 4 {
		for j := range 4 {
			out[i*4+j] = m[j*4+i]
		}
	}
	return
}

// InverseAffine rejects non-finite, singular, and non-affine matrices.
func (m mat4[F]) InverseAffine() (mat4[F], bool) {
	for _, v := range m {
		if !IsFinite(float64(v)) {
			return mat4[F]{}, false
		}
	}
	if m[3] != 0 || m[7] != 0 || m[11] != 0 || m[15] != 1 {
		return mat4[F]{}, false
	}
	a, b, c, d, e, f, g, h, i := float64(m[0]), float64(m[4]), float64(m[8]), float64(m[1]), float64(m[5]), float64(m[9]), float64(m[2]), float64(m[6]), float64(m[10])
	det := a*(e*i-f*h) - b*(d*i-f*g) + c*(d*h-e*g)
	if det == 0 || !IsFinite(det) {
		return mat4[F]{}, false
	}
	out := identity[F]()
	out[0], out[4], out[8] = F((e*i-f*h)/det), F((c*h-b*i)/det), F((b*f-c*e)/det)
	out[1], out[5], out[9] = F((f*g-d*i)/det), F((a*i-c*g)/det), F((c*d-a*f)/det)
	out[2], out[6], out[10] = F((d*h-e*g)/det), F((b*g-a*h)/det), F((a*e-b*d)/det)
	t := out.Direction(vec3[F]{m[12], m[13], m[14]}).Scale(-1)
	out[12], out[13], out[14] = t.X, t.Y, t.Z
	for _, v := range out {
		if !IsFinite(float64(v)) {
			return mat4[F]{}, false
		}
	}
	return out, true
}

// Determinant3 returns the determinant of m's upper-left 3x3 block in float64 precision.
func (m mat4[F]) Determinant3() float64 {
	return float64(m[0])*(float64(m[5])*float64(m[10])-float64(m[9])*float64(m[6])) - float64(m[4])*(float64(m[1])*float64(m[10])-float64(m[9])*float64(m[2])) + float64(m[8])*(float64(m[1])*float64(m[6])-float64(m[5])*float64(m[2]))
}

// Transformed returns the axis-aligned bounding box enclosing b's eight corners transformed by m.
func (b AABB) Transformed(m mat4[f32]) (out AABB) {
	if !b.IsValid() {
		return
	}
	for _, x := range []float32{b.Min.X, b.Max.X} {
		for _, y := range []float32{b.Min.Y, b.Max.Y} {
			for _, z := range []float32{b.Min.Z, b.Max.Z} {
				out.Include(m.Point(vec3[f32]{x, y, z}))
			}
		}
	}
	return
}

// Inverse returns the inverse of any invertible 4×4 matrix, a projection as
// well as an affine transform, and false with the zero matrix for one that is
// singular or not finite. It eliminates in float64. For an affine transform,
// InverseAffine is cheaper.
func (m mat4[F]) Inverse() (mat4[F], bool) {
	var a [4][8]float64
	for r := range 4 {
		for c := range 4 {
			a[r][c] = float64(m[c*4+r])
		}
		a[r][r+4] = 1
	}
	for c := range 4 {
		p := c
		for r := c + 1; r < 4; r++ {
			if math.Abs(a[r][c]) > math.Abs(a[p][c]) {
				p = r
			}
		}
		if math.Abs(a[p][c]) < 1e-30 || math.IsNaN(a[p][c]) || math.IsInf(a[p][c], 0) {
			return mat4[F]{}, false
		}
		a[c], a[p] = a[p], a[c]
		d := a[c][c]
		for k := range 8 {
			a[c][k] /= d
		}
		for r := range 4 {
			if r == c {
				continue
			}
			d = a[r][c]
			for k := range 8 {
				a[r][k] -= d * a[c][k]
			}
		}
	}
	var inv mat4[F]
	for r := range 4 {
		for c := range 4 {
			inv[c*4+r] = F(a[r][c+4])
			if !IsFinite(float64(inv[c*4+r])) {
				return mat4[F]{}, false
			}
		}
	}
	return inv, true
}

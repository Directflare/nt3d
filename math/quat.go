// Copyright (c) 2026 Neomantra Corp.

package nt3dmath

import "math"

// quat is a rotation as a unit quaternion (X, Y, Z, W) in f32, the order
// glTF and animation tracks store. Quatd is its f64 counterpart.
type quat[F Float] struct {
	X, Y, Z, W F
}

// QuatIdentity is no rotation: (0, 0, 0, 1).
func QuatIdentity[F Float]() quat[F] { return quat[F]{W: F(1.0)} }

// D returns q in f64.
func (q quat[f32]) f64_Quat() quat[f64] {
	return quat[f64]{f64(q.X), f64(q.Y), f64(q.Z), f64(q.W)}
}

// quat returns q rounded to f32.
func (q quat[f64]) f32_Quat() quat[f32] {
	return quat[f32]{f32(q.X), f32(q.Y), f32(q.Z), f32(q.W)}
}

// Dot returns the 4D inner product a · b.
func (a quat[F]) Dot(b quat[F]) F { return a.X*b.X + a.Y*b.Y + a.Z*b.Z + a.W*b.W }

// IsFinite reports whether all components of q are finite numbers.
func (q quat[F]) IsFinite() bool {
	x, y, z, w := f64(q.X), f64(q.Y), f64(q.Z), f64(q.W)

	return !math.IsNaN(x) && !math.IsInf(x, 0) &&
		!math.IsNaN(y) && !math.IsInf(y, 0) &&
		!math.IsNaN(z) && !math.IsInf(z, 0) &&
		!math.IsNaN(w) && !math.IsInf(w, 0)
}

// NormSq returns x^2 + y^2 + z^2 + w^2.
func (q quat[F]) NormSq() F {
	return q.X*q.X + q.Y*q.Y + q.Z*q.Z + q.W*q.W
}

// Norm returns sqrt(NormSq).
func (q quat[F]) Norm() f64 {
	return math.Sqrt(f64(q.NormSq()))
}

// Normalize returns q scaled to unit length, or Identity if q is zero.
func (q quat[F]) Normalize() quat[F] {
	n := q.Norm()
	if n == 0 || math.IsNaN(n) || math.IsInf(n, 0) {
		return QuatIdentity[F]()
	}
	inv := F(1.0 / n)
	return quat[F]{q.X * inv, q.Y * inv, q.Z * inv, q.W * inv}
}

// Neg returns -q (which represents the same 3D rotation on SO(3)).
func (q quat[F]) Neg() quat[F] { return quat[F]{-q.X, -q.Y, -q.Z, -q.W} }

// Conj returns the quaternion conjugate (-x, -y, -z, w). For unit quaternions, Conj == Inv.
func (q quat[F]) Conj() quat[F] { return quat[F]{-q.X, -q.Y, -q.Z, q.W} }

// Mul returns the Hamilton product a ⊗ b. Rotating by a.Mul(b) applies b first, then a.
func (a quat[F]) Mul(b quat[F]) quat[F] {
	return quat[F]{
		X: a.W*b.X + a.X*b.W + a.Y*b.Z - a.Z*b.Y,
		Y: a.W*b.Y - a.X*b.Z + a.Y*b.W + a.Z*b.X,
		Z: a.W*b.Z + a.X*b.Y - a.Y*b.X + a.Z*b.W,
		W: a.W*b.W - a.X*b.X - a.Y*b.Y - a.Z*b.Z,
	}
}

// QuatdAxisAngle returns the unit quaternion rotating around axis by radians (right-handed).
func QuatdAxisAngle[F Float](axis vec3[F], radians f64) quat[F] {
	u := axis.Normalize()
	if u.LenSq() == 0 {
		return QuatIdentity[F]()
	}
	half := 0.5 * radians
	s, c := F(math.Sin(half)), F(math.Cos(half))
	return quat[F]{X: F(u.X * s), Y: F(u.Y * s), Z: F(u.Z * s), W: F(c)}.Normalize()
}

// Rotate rotates v by unit quaternion q.
func (q quat[F]) Rotate(v vec3[F]) vec3[F] {
	qv := vec3[F]{X: q.X, Y: q.Y, Z: q.Z}
	t := qv.Cross(v).Scale(2)
	return v.Add(t.Scale(q.W)).Add(qv.Cross(t))
}

// Basis returns the world-space right (+X), up (+Y), and forward (-Z) unit axes of q.
func (q quat[F]) Basis() (right, up, forward vec3[F]) {
	u := q.Normalize()
	right = u.Rotate(vec3[F]{X: 1})
	up = u.Rotate(vec3[F]{Y: 1})
	forward = u.Rotate(vec3[F]{Z: -1})
	return
}

// QuatdFromBasis constructs a unit camera-to-world quaternion from orthonormal world
// axes where camera-local +X = right, +Y = up, and -Z = forward.
func QuatFromBasis[F Float](right, up, forward vec3[F]) quat[F] {
	back := forward.Scale(-1)
	m00, m10, m20 := right.X, right.Y, right.Z
	m01, m11, m21 := up.X, up.Y, up.Z
	m02, m12, m22 := back.X, back.Y, back.Z

	tr := m00 + m11 + m22
	var q quat[F]
	if tr > 0 {
		s := F(math.Sqrt(f64(tr)+1.0) * 2)
		q = quat[F]{
			X: (m21 - m12) / s,
			Y: (m02 - m20) / s,
			Z: (m10 - m01) / s,
			W: 0.25 * s,
		}
	} else if m00 > m11 && m00 > m22 {
		s := F(math.Sqrt(1.0+f64(m00-m11-m22)) * 2)
		q = quat[F]{
			X: 0.25 * s,
			Y: (m01 + m10) / s,
			Z: (m02 + m20) / s,
			W: (m21 - m12) / s,
		}
	} else if m11 > m22 {
		s := F(math.Sqrt(1.0+f64(m11-m00-m22)) * 2)
		q = quat[F]{
			X: (m01 + m10) / s,
			Y: 0.25 * s,
			Z: (m12 + m21) / s,
			W: (m02 - m20) / s,
		}
	} else {
		s := F(math.Sqrt(1.0+f64(m22-m00-m11)) * 2)
		q = quat[F]{
			X: (m02 + m20) / s,
			Y: (m12 + m21) / s,
			Z: 0.25 * s,
			W: (m10 - m01) / s,
		}
	}
	return q.Normalize()
}

// QuatdLookRotation constructs a unit camera-to-world quaternion aiming local -Z along
// forward with camera +Y aligned toward worldUp. Collinear forward and worldUp
// select a deterministic orthogonal up axis without NaN.
func QuatdLookRotation[F Float](forward, worldUp vec3[F]) quat[F] {
	f := forward.Normalize()
	if f.LenSq() == 0 {
		f = vec3[F]{Y: 1}
	}
	uRef := worldUp.Normalize()
	if uRef.LenSq() == 0 {
		uRef = vec3[F]{Z: 1}
	}
	right := f.Cross(uRef)
	if right.LenSq() < 1e-16 {
		alt := vec3[F]{Y: 1}
		if math.Abs(f64(f.Y)) > 0.9 {
			alt = vec3[F]{X: 1}
		}
		right = f.Cross(alt)
	}
	right = right.Normalize()
	up := right.Cross(f).Normalize()
	return QuatFromBasis[F](right, up, f)
}

// Slerp performs shortest-arc spherical linear interpolation between unit
// quaternions a (u=0) and b (u=1).
func (a quat[F]) Slerp(b quat[F], u f64) quat[F] {
	a = a.Normalize()
	b = b.Normalize()
	d := a.Dot(b)
	if d < 0 {
		b = b.Neg()
		d = -d
	}
	if u <= 0 {
		return a
	}
	if u >= 1 {
		return b
	}
	if d > 1-1e-9 {
		return quat[F]{
			X: a.X + F(u)*(b.X-a.X),
			Y: a.Y + F(u)*(b.Y-a.Y),
			Z: a.Z + F(u)*(b.Z-a.Z),
			W: a.W + F(u)*(b.W-a.W),
		}.Normalize()
	}
	theta := math.Acos(math.Min(1, f64(d)))
	sinTheta := math.Sin(theta)
	wa := math.Sin((1-u)*theta) / sinTheta
	wb := math.Sin(u*theta) / sinTheta
	return quat[F]{
		X: F(wa)*a.X + F(wb)*b.X,
		Y: F(wa)*a.Y + F(wb)*b.Y,
		Z: F(wa)*a.Z + F(wb)*b.Z,
		W: F(wa)*a.W + F(wb)*b.W,
	}.Normalize()
}

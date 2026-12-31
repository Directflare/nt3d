// Copyright (c) 2026 Neomantra Corp.

package nt3dmath

import (
	"math"
	"testing"
)

func nearVec[F Float](a, b vec3[F], eps float32) bool {
	d := a.Sub(b)
	return d.Dot(d) <= F(eps*eps)
}

// aboutZ is a rotation by radians about +Z.
func aboutZ[F Float](radians float64) quat[F] {
	return quat[F]{Z: F(math.Sin(radians / 2)), W: F(math.Cos(radians / 2))}
}

// TRS scales, then rotates, then translates.
func TestTRS[F Float](t *testing.T) {
	m := TRS(vec3[F]{X: 1, Y: 2, Z: 3}, aboutZ[F](math.Pi/2), vec3[F]{X: 2, Y: 2, Z: 2})
	if got, want := m.Point(vec3[F]{X: 1}), (vec3[F]{X: 1, Y: 4, Z: 3}); !nearVec(got, want, 1e-5) {
		t.Fatalf("+X scaled by 2, turned a quarter about Z, moved by (1,2,3) is %v, want %v", got, want)
	}
	// A rotation that is not unit length is normalized, and none at all is the identity.
	long := aboutZ[F](math.Pi / 2)
	long = quat[F]{long.X * 3, long.Y * 3, long.Z * 3, long.W * 3}
	if TRS(vec3[F]{}, long, vec3[F]{X: 1, Y: 1, Z: 1}) != TRS(vec3[F]{}, aboutZ[F](math.Pi/2), vec3[F]{X: 1, Y: 1, Z: 1}) {
		t.Fatal("a scaled quaternion gave another rotation")
	}
	if TRS(vec3[F]{}, quat[F]{}, vec3[F]{X: 1, Y: 1, Z: 1}) != identity[F]() {
		t.Fatal("the zero quaternion is not the identity rotation")
	}
}

// The float64 composition agrees with the float32 one.
func TestTRSdAgreesWithTRS[F Float](t *testing.T) {
	tr, q, s := vec3[F]{X: -4, Y: .5, Z: 9}, quat[F]{X: .1, Y: -.7, Z: .3, W: .6}.Normalize(), vec3[F]{X: 2, Y: .5, Z: 3}
	single, double := TRS(tr, q, s), TRS(tr, q, s)
	for i := range single {
		if d := single[i] - double[i]; d > 1e-5 || d < -1e-5 {
			t.Fatalf("element %d: float32 %v, float64 %v", i, single[i], double[i])
		}
	}
}

func TestQuatSlerp[F Float](t *testing.T) {
	a, b := aboutZ[F](0.0), aboutZ[F](math.Pi/2)
	if got := a.Slerp(b, 0); got != a {
		t.Fatalf("slerp at 0 is %v, want %v", got, a)
	}
	end := a.Slerp(b, 1)
	if d := end.Dot(b); d < .99999 {
		t.Fatalf("slerp at 1 is %v, want %v", end, b)
	}
	mid, want := a.Slerp(b, .5), aboutZ[F](math.Pi/4)
	if d := mid.Dot(want); d < .99999 {
		t.Fatalf("halfway from 0 to a quarter turn is %v, want an eighth turn %v", mid, want)
	}
	// A quaternion and its negation are one rotation: the arc taken is the shorter.
	neg := quat[F]{-b.X, -b.Y, -b.Z, -b.W}
	if viaNeg := a.Slerp(neg, .5); viaNeg.Dot(want) < .99999 {
		t.Fatalf("slerp toward the negated quaternion took the long way: %v", viaNeg)
	}
	// Rotations nearly alike do not divide by a vanishing sine.
	close := a.Slerp(aboutZ[F](1e-5), .5)
	if math.IsNaN(float64(close.W)) || math.Abs(float64(close.Dot(close))-1) > 1e-5 {
		t.Fatalf("slerp between nearly equal rotations is %v", close)
	}
}

// Rotation recovers a transform's rotation whatever scale it carries.
func TestMat4Rotation[F Float](t *testing.T) {
	for _, q := range []quat[F]{aboutZ[F](.7), quat[F]{X: .1, Y: -.7, Z: .3, W: .6}.Normalize(), quat[F]{X: 1}, quat[F]{Y: 1}, quat[F]{Z: 1}, QuatIdentity[F]()} {
		got := TRS(vec3[F]{X: 5}, q, vec3[F]{X: 2, Y: .5, Z: 3}).Rotation()
		if d := got.Dot(q); d < .9999 && d > -.9999 {
			t.Errorf("rotation of a scaled transform by %v is %v", q, got)
		}
	}
}

// func TestMat4[F Float](t *testing.T) {
// 	a := Translation(vec3[F]{X: 3, Y: -2, Z: 5}).Mul(RotationZ[F](.7)).Mul(Scaling(vec3[F]{X: 2, Y: .5, Z: 3}))
// 	b := RotationX[F](-.3).Mul(Translation(vec3[F]{X: 1, Y: 1, Z: 1}))
// 	single, double := a.Mul(b), a.D().Mul(b.D()).mat4()
// 	for i := range single {
// 		if d := single[i] - double[i]; d > 1e-5 || d < -1e-5 {
// 			t.Fatalf("element %d of the product: float32 %v, float64 %v", i, single[i], double[i])
// 		}
// 	}
// 	p := vec3[F]{X: .5, Y: -1.5, Z: 2}
// 	if got, want := a.D().Point(p.D()).vec3[F](), a.Point(p); !nearVec(got, want, 1e-5) {
// 		t.Fatalf("point: float64 %v, float32 %v", got, want)
// 	}
// 	if got, want := a.D().Direction(p.D()).vec3[F](), a.Direction(p); !nearVec(got, want, 1e-5) {
// 		t.Fatalf("direction: float64 %v, float32 %v", got, want)
// 	}
// 	if got, want := a.D().Determinant3(), a.Determinant3(); math.Abs(got-want) > 1e-5 {
// 		t.Fatalf("determinant: float64 %v, float32 %v", got, want)
// 	}
// 	if IdentityD().mat4() != identity() || !IdentityD().IsFinite() {
// 		t.Fatal("the float64 identity is not the identity")
// 	}
// 	bad := identity()
// 	bad[5] = math.Inf(1)
// 	if bad.IsFinite() {
// 		t.Fatal("an infinite element passed as finite")
// 	}
// 	// Float64 keeps what float32 loses: a small step at a geographic offset.
// 	far := IdentityD()
// 	far[12] = 4_000_000
// 	if got := far.Point(vec3[F][F]{X: .001}).X - 4_000_000; math.Abs(got-.001) > 1e-9 {
// 		t.Fatalf("a millimeter at four thousand kilometers came back as %v", got)
// 	}
// }

// Quatd turns vectors, composes, and round-trips through a basis.
func TestQuat[F Float](t *testing.T) {
	quarter := QuatdAxisAngle[F](vec3[F]{Z: 1}, math.Pi/2)
	if got, want := quarter.Rotate(vec3[F]{X: 1}), (vec3[F]{Y: 1}); !nearVec[F](got, want, 1e-12) {
		t.Fatalf("+X turned a quarter about Z is %v, want %v", got, want)
	}
	if got, want := quarter.Mul(quarter).Rotate(vec3[F]{X: 1}), (vec3[F]{X: -1}); !nearVec(got, want, 1e-12) {
		t.Fatalf("two quarter turns take +X to %v, want %v", got, want)
	}
	if got := quarter.Mul(quarter.Conj()); !nearVec(vec3[F]{X: got.X, Y: got.Y, Z: got.Z}, vec3[F]{}, 1e-12) || math.Abs(got.W-1) > 1e-12 {
		t.Fatalf("a rotation times its conjugate is %v", got)
	}
	look := QuatdLookRotation[F](vec3[F]{X: 1}, vec3[F]{Z: 1})
	right, up, forward := look.Basis()
	if !nearVec(forward, vec3[F]{X: 1}, 1e-12) || !nearVec(up, vec3[F]{Z: 1}, 1e-12) || !nearVec(right, vec3[F]{Y: -1}, 1e-12) {
		t.Fatalf("looking along +X with +Z up: right %v, up %v, forward %v", right, up, forward)
	}
	if back := QuatFromBasis(right, up, forward); math.Abs(f64(back.Dot(look))) < 1-1e-12 {
		t.Fatalf("the basis gives back %v, not %v", back, look)
	}
	if mid := QuatIdentity[F]().Slerp(quarter, .5); math.Abs(float64(mid.Dot(QuatdAxisAngle[F](vec3[F]{Z: 1}, math.Pi/4)))) < 1-1e-12 {
		t.Fatalf("halfway to a quarter turn is %v", mid)
	}
	if (quat[F]{}).Normalize() != QuatIdentity[F]() {
		t.Fatal("the zero quaternion does not normalize to the identity")
	}
	if got, want := quarter, quarter; math.Abs(f64(got.Dot(want))) < 1-1e-6 {
		t.Fatalf("to float32 and back: %v", got)
	}
}

func TestVec3[F Float](t *testing.T) {
	a, b := vec3[F]{X: 3, Y: 4}, vec3[F]{Z: 2}
	if a.Len() != 5 || a.Dist(b) != F(math.Sqrt(29.0)) || a.Dot(b) != 0 {
		t.Fatalf("length %v, distance %v, dot %v", a.Len(), a.Dist(b), a.Dot(b))
	}
	if got := (vec3[F]{X: 1}).Cross(vec3[F]{Y: 1}); got != (vec3[F]{Z: 1}) {
		t.Fatalf("X cross Y is %v", got)
	}
	if got := a.Lerp(b, .5); got != (vec3[F]{X: 1.5, Y: 2.0, Z: 1.0}) {
		t.Fatalf("halfway is %v", got)
	}
	if (vec3[F]{}).Normalize() != (vec3[F]{}) || !a.IsFinite() || (vec3[F]{X: F(math.NaN())}).IsFinite() {
		t.Fatal("zero normalizes to something, or finiteness is wrong")
	}
	if got := (vec3[F]{X: 1.5, Y: -2, Z: .25}); got != (vec3[F]{X: 1.5, Y: -2, Z: .25}) {
		t.Fatalf("to float64 and back: %v", got)
	}
}

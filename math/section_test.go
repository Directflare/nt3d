// Copyright (c) 2026 Neomantra Corp.

package nt3dmath

import (
	"math"
	"testing"
)

// A plane cuts a box in a convex polygon of three to six corners, each on
// the plane and on the box's surface, in order around it and wound
// counterclockwise seen from the normal's side: a square across an axis, a
// triangle at a corner, a hexagon across the long diagonal, and the same
// when the box is turned and stretched. A plane that misses gives nothing.
func TestBoxSectionIsThePlanesPolygon[F Float](t *testing.T) {
	lower, upper := vec3[F]{-1, -2, -3}, vec3[F]{1, 2, 3}
	turned := Translation(vec3[F]{5, -4, 2}).Mul(RotationZ[F](.7)).Mul(RotationX[F](-.5)).Mul(Scaling(vec3[F]{2, 1, .5}))
	for _, m := range []mat4[F]{identity[F](), turned} {
		toBox, ok := m.InverseAffine()
		if !ok {
			t.Fatal("no inverse")
		}
		center := m.Point(vec3[F]{})
		// A plane of the box's own space, as m takes it: its normal goes
		// by the inverse's transpose.
		normals := toBox.Transpose()
		for name, c := range map[string]struct {
			normal  vec3[F]
			beyond  f32 // The plane's offset from the box's center along normal.
			corners int
		}{
			"across z":     {normals.Direction(vec3[F]{Z: 1}), 0, 4},
			"across x":     {normals.Direction(vec3[F]{X: -1}), .3, 4},
			"the diagonal": {normals.Direction(vec3[F]{X: 1 / 1., Y: 1 / 2., Z: 1 / 3.}), 0, 6},
			"oblique":      {vec3[F]{.3, -.8, .5}, .2, 0},
			"missing":      {vec3[F]{0, 0, 1}, 1000, -1},
		} {
			offset := c.normal.Dot(center) + F(c.beyond)
			got := BoxSection(lower, upper, m, c.normal, offset, nil)
			switch {
			case c.corners < 0:
				if len(got) != 0 {
					t.Errorf("%s: a plane that misses the box cut %d corners", name, len(got))
				}
				continue
			case c.corners > 0 && len(got) != c.corners, len(got) < 3 || len(got) > 6:
				t.Errorf("%s: %d corners, want %d", name, len(got), c.corners)
				continue
			}
			turns := f64(0)
			for i, p := range got {
				if d := c.normal.Dot(p) - offset; math.Abs(f64(d)) > 1e-3 {
					t.Errorf("%s: corner %d is %v off the plane", name, i, d)
				}
				// On the box's surface: inside it, and on an edge, so on at
				// least two of its faces.
				b := toBox.Point(p)
				faces := 0
				for _, e := range [3][3]F{{b.X, lower.X, upper.X}, {b.Y, lower.Y, upper.Y}, {b.Z, lower.Z, upper.Z}} {
					if e[0] < e[1]-1e-3 || e[0] > e[2]+1e-3 {
						t.Errorf("%s: corner %d is outside the box at %v", name, i, b)
					}
					if math.Abs(f64(e[0]-e[1])) < 1e-3 || math.Abs(f64(e[0]-e[2])) < 1e-3 {
						faces++
					}
				}
				if faces < 2 {
					t.Errorf("%s: corner %d at %v is not on an edge of the box", name, i, b)
				}
				a, b2 := got[(i+1)%len(got)].Sub(p), got[(i+2)%len(got)].Sub(got[(i+1)%len(got)])
				turn := f64(a.Cross(b2).Dot(c.normal))
				if turn < -1e-4 {
					t.Errorf("%s: the polygon turns clockwise at corner %d", name, i)
				}
				turns += turn
			}
			if turns <= 0 {
				t.Errorf("%s: the polygon does not wind counterclockwise about the normal", name)
			}
		}
	}
	// What is there already is kept, and a plane through a face only
	// touches.
	kept := BoxSection(lower, upper, identity[F](), vec3[F]{Z: 1}, 0, []vec3[F]{{9, 9, 9}})
	if len(kept) != 5 || kept[0] != (vec3[F]{9, 9, 9}) {
		t.Errorf("appending to a slice gave %v", kept)
	}
	if got := BoxSection(lower, upper, identity[F](), vec3[F]{Z: 1}, 3.0001, nil); len(got) != 0 {
		t.Errorf("a plane just beyond a face cut %d corners", len(got))
	}
	if got := BoxSection(lower, upper, identity[F](), vec3[F]{Z: F(math.NaN())}, 0, nil); len(got) != 0 {
		t.Errorf("a plane that is not a number cut %d corners", len(got))
	}
}

package nt3dmath

// Not exported aliases
type f32 = float32
type f64 = float64

type Float interface {
	f32 | f64
}

type Vec3 = vec3[f32]
type Vec3d = vec3[f64]

type Mat4 = mat4[f32]
type Mat4d = mat4[f64]

type Quat = quat[f32]
type Quatd = quat[f64]

var Identity = identity[f32]
var Identityd = identity[f64]

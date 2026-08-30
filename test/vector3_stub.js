// Minimal THREE.Vector3 stub covering exactly the API surface geometry.js and
// builder.js use, for headless Node testing without a real browser/WebGL.
class Vector3 {
  constructor(x = 0, y = 0, z = 0) { this.x = x; this.y = y; this.z = z; }
  clone() { return new Vector3(this.x, this.y, this.z); }
  copy(v) { this.x = v.x; this.y = v.y; this.z = v.z; return this; }
  set(x, y, z) { this.x = x; this.y = y; this.z = z; return this; }
  add(v) { this.x += v.x; this.y += v.y; this.z += v.z; return this; }
  sub(v) { this.x -= v.x; this.y -= v.y; this.z -= v.z; return this; }
  addVectors(a, b) { this.x = a.x + b.x; this.y = a.y + b.y; this.z = a.z + b.z; return this; }
  subVectors(a, b) { this.x = a.x - b.x; this.y = a.y - b.y; this.z = a.z - b.z; return this; }
  multiplyScalar(s) { this.x *= s; this.y *= s; this.z *= s; return this; }
  addScaledVector(v, s) { this.x += v.x * s; this.y += v.y * s; this.z += v.z * s; return this; }
  dot(v) { return this.x * v.x + this.y * v.y + this.z * v.z; }
  crossVectors(a, b) {
    const ax = a.x, ay = a.y, az = a.z, bx = b.x, by = b.y, bz = b.z;
    this.x = ay * bz - az * by;
    this.y = az * bx - ax * bz;
    this.z = ax * by - ay * bx;
    return this;
  }
  length() { return Math.sqrt(this.x * this.x + this.y * this.y + this.z * this.z); }
  lengthSq() { return this.x * this.x + this.y * this.y + this.z * this.z; }
  normalize() { const l = this.length(); if (l > 1e-15) { this.x /= l; this.y /= l; this.z /= l; } return this; }
  distanceTo(v) { return Math.sqrt((this.x - v.x) ** 2 + (this.y - v.y) ** 2 + (this.z - v.z) ** 2); }
  distanceToSquared(v) { return (this.x - v.x) ** 2 + (this.y - v.y) ** 2 + (this.z - v.z) ** 2; }
  negate() { this.x = -this.x; this.y = -this.y; this.z = -this.z; return this; }
  applyAxisAngle(axis, angle) {
    // Rodrigues' rotation formula, matching THREE.Vector3's own semantics
    // (axis assumed unit-length, right-hand rule).
    const cos = Math.cos(angle), sin = Math.sin(angle);
    const kx = axis.x, ky = axis.y, kz = axis.z;
    const vx = this.x, vy = this.y, vz = this.z;
    const kDotV = kx * vx + ky * vy + kz * vz;
    const cx = ky * vz - kz * vy, cy = kz * vx - kx * vz, cz = kx * vy - ky * vx;
    this.x = vx * cos + cx * sin + kx * kDotV * (1 - cos);
    this.y = vy * cos + cy * sin + ky * kDotV * (1 - cos);
    this.z = vz * cos + cz * sin + kz * kDotV * (1 - cos);
    return this;
  }
}
class Vector2 {
  constructor(x = 0, y = 0) { this.x = x; this.y = y; }
}
module.exports = { Vector3, Vector2 };

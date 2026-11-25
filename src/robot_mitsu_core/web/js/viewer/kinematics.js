// viewer/kinematics.js - OWNER: UI implementer A.
// Forward kinematics on the URDF model, independent of the scene graph and of
// WebGL: the chain of joint origins and axes from the model root to the tip
// link is extracted ONCE from a parsed URDFRobot, and fk() is then a handful
// of 4x4 products (a few microseconds - the mock backend's numeric IK calls it
// thousands of times per planned line).
//
// Conventions (docs/API.md 1): joints in degrees in the MODEL (URDF) frame,
// positions in millimetres in the base frame, orientation as [rx, ry, rz]
// degrees, Euler sxyz (roll about fixed X, pitch about fixed Y, yaw about
// fixed Z), i.e. R = Rz(rz) * Ry(ry) * Rx(rx).
import * as THREE from '../../vendor/three/three.module.js';

const DEG = Math.PI / 180;

/** Chain of the joints between the model root and `tipLink`.
 *  -> { joints: [{ name, origin: Matrix4, axis: Vector3, type, index }], names } or null when the
 *  tip link or one of the named joints is not in the model. `index` = position in jointNames, -1 = fixed. */
export function buildChain(robot, jointNames, tipLink) {
  const tip = robot.links && robot.links[tipLink];
  if (!tip) return null;
  const joints = [];
  for (let node = tip; node && node !== robot; node = node.parent) {
    if (!node.isURDFJoint) continue;
    // origPosition / origQuaternion exist once a value was set; before that the node still holds its origin
    const pos = node.origPosition || node.position;
    const quat = node.origQuaternion || node.quaternion;
    joints.unshift({
      name: node.urdfName || node.name,
      origin: new THREE.Matrix4().compose(pos.clone(), quat.clone(), new THREE.Vector3(1, 1, 1)),
      axis: node.axis.clone().normalize(),
      type: node.jointType,
      index: jointNames.indexOf(node.urdfName || node.name),
    });
  }
  for (const name of jointNames) if (!joints.some((j) => j.name === name)) return null;
  // the root itself may carry a transform (it does not in this model, but a URDF may)
  return { joints, names: jointNames.slice() };
}

const _m = new THREE.Matrix4();
const _r = new THREE.Matrix4();
const _e = new THREE.Euler();
const _q = new THREE.Quaternion();

/** World transform of the tip for joints `deg` (degrees) -> `out` (Matrix4, metres). */
export function fkMatrix(chain, deg, out) {
  out.identity();
  for (const j of chain.joints) {
    out.multiply(j.origin);
    if (j.index < 0) continue;
    const v = Number(deg[j.index]) || 0;
    if (j.type === 'revolute' || j.type === 'continuous') {
      _q.setFromAxisAngle(j.axis, v * DEG);
      out.multiply(_r.makeRotationFromQuaternion(_q));
    } else if (j.type === 'prismatic') {
      out.multiply(_r.makeTranslation(j.axis.x * v, j.axis.y * v, j.axis.z * v));
    }
  }
  return out;
}

/** -> { pos_mm: [x, y, z], rpy_deg: [rx, ry, rz] } */
export function fkPose(chain, deg) {
  fkMatrix(chain, deg, _m);
  const e = _m.elements;
  _e.setFromRotationMatrix(_m, 'ZYX');
  return {
    pos_mm: [e[12] * 1000, e[13] * 1000, e[14] * 1000],
    rpy_deg: [_e.x / DEG, _e.y / DEG, _e.z / DEG],
  };
}

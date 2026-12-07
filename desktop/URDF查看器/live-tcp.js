import { Matrix4, Vector3 } from 'three';

const baseInverse = new Matrix4();
const tcpInBase = new Matrix4();
const offsetTransform = new Matrix4();
const result = new Vector3();

// Scene matrices are in metres. Convert the local TCP offset once at the boundary.
export function toolPositionMm(base, flange, offsetMm) {
  base.updateWorldMatrix(true, false);
  flange.updateWorldMatrix(true, false);
  baseInverse.copy(base.matrixWorld).invert();
  offsetTransform.makeTranslation(...offsetMm.map(value => value / 1000));
  tcpInBase.multiplyMatrices(baseInverse, flange.matrixWorld).multiply(offsetTransform);
  return result.setFromMatrixPosition(tcpInBase).multiplyScalar(1000);
}

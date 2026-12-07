export function solvePosition(start, bounds, target, position) {
  let angles = [...start];
  const toleranceMeters = 0.0005;
  for (let iteration = 0; iteration < 1200; iteration++) {
    const point = position(angles);
    const residual = target.clone().sub(point);
    if (residual.length() <= toleranceMeters) break;

    // Negative gradient of half the squared Cartesian distance: J^T (target - point).
    const columns = angles.map((angle, index) => {
      const [min, max] = bounds[index];
      const low = Math.max(min, angle - 0.0001);
      const high = Math.min(max, angle + 0.0001);
      if (high <= low) return point.clone().multiplyScalar(0);
      const probe = [...angles];
      probe[index] = low;
      const left = position(probe);
      probe[index] = high;
      return position(probe).sub(left).divideScalar(high - low);
    });
    const direction = columns.map(column => column.dot(residual));
    const gradientNorm = direction.reduce((sum, v) => sum + v*v, 0);
    if (gradientNorm < 1e-20) break;
    const derivative = point.clone().multiplyScalar(0);
    columns.forEach((column, index) => derivative.addScaledVector(column, direction[index]));
    let step = Math.min(gradientNorm / Math.max(derivative.lengthSq(), 1e-20),
                        0.15 / Math.max(...direction.map(Math.abs)));
    let accepted = false;
    for (let attempt = 0; attempt < 22; attempt++, step *= 0.5) {
      const next = angles.map((angle, i) =>
        Math.max(bounds[i][0], Math.min(bounds[i][1], angle + step * direction[i])));
      if (position(next).distanceToSquared(target) < residual.lengthSq() - 1e-18) {
        angles = next;
        accepted = true;
        break;
      }
    }
    if (!accepted) break;
  }
  return {angles, distance: position(angles).distanceTo(target)};
}

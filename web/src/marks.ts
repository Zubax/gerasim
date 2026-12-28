// Things that are drawn over the parts: points and lines whose size does not depend on the distance.

import { instancedBufferAttribute, shapeCircle } from "three/tsl";
import { Group, InstancedBufferAttribute, Line2NodeMaterial, type Object3D, PointsNodeMaterial, Sprite } from "three/webgpu";
import { LineSegments2 } from "three/addons/lines/webgpu/LineSegments2.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import type { Vec3 } from "./model.ts";

export interface Mark {
  object: Object3D;
  /** Replaces the lines, each of which is a sequence of points, and the dots. */
  set(lines: Vec3[][], dots: Vec3[]): void;
  dispose(): void;
}

export function makeMark(color: number, width = 3): Mark {
  const object = new Group();
  const lineMaterial = new Line2NodeMaterial({ color, linewidth: width, depthTest: false, transparent: true });
  const clear = () => {
    for (const child of [...object.children] as (LineSegments2 | Sprite)[]) {
      child.removeFromParent();
      if (child instanceof Sprite) child.material.dispose();
      else child.geometry.dispose();
    }
  };
  return {
    object,
    set(lines, dots) {
      clear();
      const points = lines.flatMap((line) => line.slice(1).flatMap((p, i) => [...line[i]!, ...p]));
      if (points.length) {
        const geometry = new LineSegmentsGeometry();
        geometry.setPositions(points);
        const segments = new LineSegments2(geometry, lineMaterial);
        segments.renderOrder = 11;
        segments.frustumCulled = false;
        object.add(segments);
      }
      if (dots.length) {
        const material = new PointsNodeMaterial({ color, size: 9, sizeAttenuation: false, depthTest: false, transparent: true });
        material.positionNode = instancedBufferAttribute(new InstancedBufferAttribute(new Float32Array(dots.flat()), 3));
        material.opacityNode = shapeCircle();
        const sprite = new Sprite(material);
        sprite.count = dots.length;
        sprite.frustumCulled = false;
        sprite.renderOrder = 12;
        object.add(sprite);
      }
    },
    dispose() {
      clear();
      lineMaterial.dispose();
      object.removeFromParent();
    },
  };
}

// ステージデータの妥当性チェック。「警備員が壁にスタックする」種類のバグを
// エディタ上で作った時点で検出するために使う（stages.jsの検証スクリプトと同じロジック）。

import { segmentBlockedByWall, circleIntersectsWall } from "./collision.js";

const ENTITY_RADIUS = 10;

export function validateStage(stage) {
  const blockedLegs = [];
  const path = stage.guard.patrolPath;
  if (path.length >= 2) {
    for (let i = 0; i < path.length; i++) {
      const a = path[i];
      const b = path[(i + 1) % path.length];
      const blocked = stage.walls.some((wall) => segmentBlockedByWall(a, b, wall, ENTITY_RADIUS));
      if (blocked) blockedLegs.push(i);
    }
  }

  const stuckPoints = [];
  const checkPoint = (label, pos) => {
    const stuck = stage.walls.some((wall) => circleIntersectsWall(pos.x, pos.y, ENTITY_RADIUS, wall));
    if (stuck) stuckPoints.push(label);
  };
  checkPoint("START", stage.start);
  checkPoint("TARGET", stage.target);
  checkPoint("GUARD", { x: stage.guard.x, y: stage.guard.y });
  stage.securityCameras.forEach((camera, i) => checkPoint(`CAMERA ${i + 1}`, camera));

  // エリアを狭くしたときなどに、盤面の外へ取り残された点
  const isOutside = (pos) => pos.x < 0 || pos.y < 0 || pos.x > stage.width || pos.y > stage.height;
  const outsidePoints = [
    ["START", stage.start],
    ["TARGET", stage.target],
    ["GUARD", stage.guard],
    ...stage.securityCameras.map((camera, i) => [`CAMERA ${i + 1}`, camera]),
    ...path.map((pos, i) => [`巡回ルートの点 ${i}`, pos]),
  ]
    .filter(([, pos]) => isOutside(pos))
    .map(([label]) => label);

  return { blockedLegs, stuckPoints, outsidePoints };
}

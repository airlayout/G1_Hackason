// エディタの妥当性チェックの動作確認（ブラウザ不要）。実行: node --test Entame/StealthGame2D/tests/
import test from "node:test";
import assert from "node:assert/strict";
import { createInitialState } from "../editorState.js";
import { validateStage } from "../editorValidate.js";

test("初期状態では、盤面の外に出ている点は無い", () => {
  assert.deepEqual(validateStage(createInitialState()).outsidePoints, []);
});

test("エリアを狭くして盤面の外に出た点を、種類ごとに知らせる", () => {
  const stage = { ...createInitialState(), width: 400 };
  stage.securityCameras = [{ x: 500, y: 100 }];
  stage.guard = { ...stage.guard, x: 200, patrolPath: [{ x: 100, y: 100 }, { x: 600, y: 100 }] };
  assert.deepEqual(validateStage(stage).outsidePoints, ["TARGET", "CAMERA 1", "巡回ルートの点 1"]);
});

test("盤面の端ちょうどの点は、外とみなさない", () => {
  const stage = createInitialState();
  stage.target = { x: stage.width, y: stage.height };
  assert.deepEqual(validateStage(stage).outsidePoints, []);
});

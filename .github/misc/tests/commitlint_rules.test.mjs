import assert from "node:assert/strict";
import { createRequire } from "node:module";
import test from "node:test";

const require = createRequire(import.meta.url);
const plugin = require("../commitlint-plugin-canonical.js");
const rule = plugin.rules["canonical-scope"];

function accepted(type, scope) {
  const [ok, message] = rule({ type, scope });
  assert.equal(typeof ok, "boolean");
  assert.ok(message.length > 0);
  return ok;
}

test("accepts one canonical trigger token", () => {
  for (const token of [
    ":building_construction:",
    ":beer:",
    ":book:",
    ":shield:",
    ":package:",
    ":art:",
  ]) {
    assert.equal(accepted("feat", token), true, token);
  }
});

test("accepts the tooling token and automation scopes", () => {
  assert.equal(accepted("chore", ":wrench:"), true);
  assert.equal(accepted("chore", "release"), true);
  assert.equal(accepted("chore", "deps"), true);
  assert.equal(accepted("build", "deps"), true);
  assert.equal(accepted("build", "deps-dev"), true);
});

test("rejects multiple tokens, unknown tokens and missing scope", () => {
  assert.equal(accepted("fix", ":beer: :shield:"), false);
  assert.equal(accepted("fix", ":beer:, :shield:"), false);
  assert.equal(accepted("fix", ":poop:"), false);
  assert.equal(accepted("fix", "multi"), false);
  assert.equal(accepted("fix", ""), false);
});

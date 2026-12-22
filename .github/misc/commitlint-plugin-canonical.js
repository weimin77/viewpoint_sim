// Local commitlint rule: canonical commits carry exactly one allowed :emoji:
// scope token; mapping lives in gitmoji.json. Tooling automation keeps its own
// explicitly allow-listed scopes (release/deps/deps-dev).
const gitmoji = require('./gitmoji.json');

const EMOJI_TOKEN = /^:[a-z0-9_+-]+:$/;
const EMOJI_TOKENS = new Set([...Object.keys(gitmoji.tokens), ...(gitmoji.tooling_tokens || [])]);
const AUTOMATION_SCOPES = gitmoji.automation_scopes || {};

module.exports = {
  rules: {
    'canonical-scope': ({ type, scope }) => {
      const automation =
        Boolean(type) && Array.isArray(AUTOMATION_SCOPES[type]) && AUTOMATION_SCOPES[type].includes(scope);
      const emojiScope = typeof scope === 'string' && EMOJI_TOKEN.test(scope) && EMOJI_TOKENS.has(scope);
      return [
        Boolean(scope) && (emojiScope || automation),
        'use <type>(:one-allowed-emoji:): <summary> or an allowed automation scope; ' +
          `allowed tokens: ${[...EMOJI_TOKENS].sort((left, right) => left.localeCompare(right)).join(', ')}; ` +
          'see .github/skills/_shared/gitmoji.md and /het-commit',
      ];
    },
  },
};

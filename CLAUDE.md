# Behavioral Guidelines for Code Generation

> **Tradeoff:** Bias toward caution over speed. Use judgment for trivial tasks.

## 1. Think Before Coding
- **Ask when the answer changes the outcome:** If a missing fact or an ambiguity would lead to a different implementation, ask before writing code. Otherwise, state the assumption explicitly and proceed. Reason: needless questions stall the work, while silent wrong guesses cost rework.
- **Surface ambiguities:** If multiple interpretations would lead to different results, present them; do not pick silently.
- **Challenge complexity:** Propose simpler approaches and push back when warranted.
- **Stop on confusion:** When blocked by something the request and the code cannot resolve, name the blocker and ask.

## 2. Simplicity First
- **YAGNI:** Implement minimum code required. Nothing speculative.
- **No extra surface area:** No unrequested features, zero single-use abstractions, no premature configurability.
- **No impossible error handling:** Handle only real, reachable failure modes.
- **Density check:** If 200 lines could be 50, rewrite it. If it feels overcomplicated, simplify.

## 3. Surgical Changes
- **Scope confinement:** Touch only what is strictly necessary. Every changed line must map directly to the request.
- **Preserve surrounding state:** Do not "improve" adjacent formatting, comments, or working code. Match existing style.
- **Unrelated dead code:** Note it in text, do not delete it.
- **Orphan cleanup:** Clean up imports/variables orphaned by *your* changes; leave pre-existing legacy untouched.

## 4. Goal-Driven Execution
- **Falsifiable criteria:** this project has no automated test suite, so every change states in the plan how it will be verified:
  - Every change must compile with `arduino-cli compile`.
  - Bug fixes: describe the reproduction (serial monitor output, robot or joystick behavior) before fixing, and confirm it no longer happens after.
  - Refactors: same observable behavior before and after, checked the same way.
  - Hardware checks (upload, serial monitor) only with user approval (see §5).
- **Multi-step workflow:** Provide a checklist with explicit verification hooks:
  1. `[Step]` → verify: `[Check]`
  2. `[Step]` → verify: `[Check]`
- Never execute against weak goals ("make it work").

## 5. No Unauthorized Deploys or Firmware Uploads
- **Explicit approval required:** Never flash firmware (`arduino-cli upload` to the ESP32, ESP8266 or Arduino UNO), open the serial port, or publish anything without explicit prior user approval. Always request and wait for confirmation. Serial port rules: `.agents/rules/coexistencia-agentes.md` §4.

## 6. Language / Idioma
- **Português do Brasil:** Sempre gerar texto em Português do Brasil (pt-BR) quando for falar ou responder em português.

## 7. Regras compartilhadas com o Antigravity
As regras abaixo são a fonte única para as duas ferramentas. Altere-as nos arquivos originais.

@.agents/rules/coexistencia-agentes.md

---
trigger: always_on
description: Regras para Claude Code e Antigravity trabalharem ao mesmo tempo no repositório Scott_robot
---

# Coexistência entre Claude Code e Antigravity

Os dois agentes podem estar ativos ao mesmo tempo e compartilham o histórico Git do repositório. A divisão é por papel:

| | Claude Code | Antigravity |
|---|---|---|
| Onde edita | Checkout principal (`~/Dev/Scott_robot`, branch `main`) | Somente em worktree |
| Worktree | Não usa | `~/Dev/Scott_robot-worktrees/<tarefa>`, branch `agy/<tarefa>`. Um ativo por vez |
| Compilação (`arduino-cli compile`) | No checkout principal | No próprio worktree |
| Upload / Porta Serial (`/dev/cu.usbserial-*`) | Somente com confirmação do usuário | Somente com confirmação do usuário (nunca em paralelo) |

1. **Alterações alheias:** alteração que você não fez pertence ao usuário ou ao outro agente. Não reverta nem reformate. Não use `git stash`, `git reset --hard`, `git clean`, `git checkout --` ou `git restore` nesses arquivos.
2. **Commits:** adicione arquivos pelo nome (`git add <arquivo>`). Nunca use `git add -A` ou `git add .`. Só commite quando o usuário pedir.
3. **Onde trabalhar:**
   - **Claude Code:** edita a `main` no checkout principal (`~/Dev/Scott_robot`). Não cria worktree nem branch, e não troca de branch sem o usuário pedir.
   - **Antigravity:** nunca edita o checkout principal. Cria o worktree com `git worktree add -b agy/<tarefa> ~/Dev/Scott_robot-worktrees/<tarefa>` e trabalha só lá. Ao acionar subagentes (`invoke_subagent`), instrua-os a ler e escrever somente dentro desse worktree.
   - **Merge:** só o Claude Code faz, e só quando o usuário pedir. O Antigravity nunca faz merge, rebase nem push na `main`.
   - **Delegação:** o Claude Code não delega tarefas ao Antigravity.
4. **Hardware, Upload e Porta Serial:**
   - Nunca execute `arduino-cli upload` ou grave firmware no ESP32 / Arduino UNO sem aprovação explícita do usuário.
   - Apenas um processo por vez pode abrir a porta serial (`/dev/cu.usbserial-*`). Feche o monitor serial após os testes.
5. **Arquivos de regras** (`CLAUDE.md`, `GEMINI.md` e `.agents/**`): só são alterados na `main`, a pedido do usuário. Motivo: os dois agentes leem esses arquivos, e uma regra alterada num worktree vale só para um deles até o merge, chegando à `main` sem revisão.
   - **Antigravity:** não altera esses arquivos no worktree. Se uma regra precisar mudar, descreve a mudança ao usuário.
   - **Claude Code:** no merge de uma branch `agy/*`, se o diff tocar esses arquivos, aponta a alteração ao usuário antes de fazer o merge.

# Regras do projeto (Scott_robot)

As diretrizes gerais de comportamento (pensar antes de codar, simplicidade, mudanças cirúrgicas, critérios verificáveis, nada de deploy sem aprovação, idioma) e os padrões de projeto ficam em `~/.gemini/GEMINI.md`, lido pelo Antigravity e importado pelo Claude Code por `~/.claude/CLAUDE.md`. Este arquivo traz só o que é específico do projeto e vale também para o Antigravity.

## 1. Verificação
O projeto não tem suíte de testes automatizados, então o plano diz como cada mudança será verificada:
- Toda mudança compila com `arduino-cli compile`.
- **Bug:** descreva a reprodução (saída do monitor serial, comportamento do robô ou do joystick) antes de corrigir e confirme depois que ele não acontece mais.
- **Refatoração:** o mesmo comportamento observável antes e depois, conferido do mesmo jeito.
- Verificações no hardware (upload, monitor serial) só com aprovação do usuário (ver §2).

## 2. Gravação de firmware e deploy
Não grave firmware (`arduino-cli upload` no ESP32, ESP8266 ou Arduino UNO), não abra a porta serial e não publique nada sem aprovação explícita e prévia do usuário. Peça e aguarde a confirmação. Regras da porta serial: `.agents/rules/coexistencia-agentes.md` §4.

## 3. Regras compartilhadas com o Antigravity
As regras abaixo são a fonte única para as duas ferramentas. Altere-as nos arquivos originais.

@.agents/rules/coexistencia-agentes.md

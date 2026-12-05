# ruff: ordem de imports (I001) e cache

**Escopo:** `robocar/pyproject.toml`, `robocar/requirements-dev.txt`, `robocar/src/`, `robocar/tests/`.

- `ruff==0.17.6` inclui `I001` (ordem de imports) nas regras padrão. Um import fora de ordem derruba o lint inteiro, mesmo sem outro problema. Ordene os imports ao criar arquivo ou import novo.
- Para corrigir só a ordem: `.venv/bin/python -m ruff check --fix --no-cache <arquivo>`, e confira que o diff contém só linhas de import e em branco.
- Não acrescente `ignore` nem `per-file-ignores` para silenciar regra. Isso enfraquece a checagem (AGENT 1.4).
- Rode o lint com `.venv/bin/python -m ruff check src tests --no-cache`. Sem `--no-cache`, o ruff cria `.ruff_cache` dentro de `robocar/`, e esse diretório entra no `git status`.

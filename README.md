# Adaptação e Controle de Manipulador Robótico (Baseado no Projeto THOR)

Repositório complementar ao Trabalho de Conclusão de Curso (TCC) contendo o *firmware* adaptado, modelos mecânicos finais, lista de materiais e ambiente de simulação cinemática para um manipulador robótico de 6 graus de liberdade (6-DOF).

---

## 📁 Estrutura do Repositório

* **`01_simulacao_python/`**: *Scripts* em Python (`main_movimento.py` e `teste_colisoes_coppelia.py`) para cálculo da cinemática direta (Denavit-Hartenberg), verificação de limites/altura do TCP e comunicação com o simulador[cite: 1].
* **`02_cena_coppelia/`**: Cena do ambiente virtual no CoppeliaSim EDU (`.ttt`) com a hierarquia de juntas (`junta1` a `junta6`), elos e detecção de colisão[cite: 1].
* **`03_modelos_stl/`**: Arquivos `.stl` utilizados na fabricação da versão final do protótipo (incluindo as adaptações estruturais e o redutor planetário 5:1)[cite: 1].
* **`04_lista_materiais/`**: Lista completa de componentes mecânicos, motores, eletrônica e elementos de fixação utilizados na montagem.
* **`05_firmware_marlin/`**: Código-fonte completo do **Marlin 2.1.2.8** modificado (incluindo alterações em `Configuration.h`, `Configuration_adv.h`, `pins_RAMPS.h` e `planner.cpp`)[cite: 1].

---

## ⚙️ Arquitetura de Hardware e Eixos

O acionamento utiliza um **Arduino Mega 2560** acoplado a uma placa **RAMPS 1.4**, expandida com **dois módulos extensores** para controlar os **7 motores de passo** (drivers A4988) alimentados por uma fonte ATX de 12 V[cite: 1]:

| Canal no Marlin | Conexão Física | Articulação / Função |
| :--- | :--- | :--- |
| **`X`** | Slot `X` (RAMPS) | Articulação 1 (Base)[cite: 1] |
| **`Y`** | Slot `Y` (RAMPS) | Articulação 3[cite: 1] |
| **`Z` e `Z2`** | Slots `Z` e `E1` (RAMPS) | Articulação 2 (acionamento duplo sincronizado)[cite: 1] |
| **`K`** | Slot `E0` (RAMPS) | Articulação 4 (remapeada no `pins_RAMPS.h`)[cite: 1] |
| **`I`** | Módulo Extensor 1 | Motor 1 do mecanismo semidiferencial do punho[cite: 1] |
| **`J`** | Módulo Extensor 2 | Motor 2 do mecanismo semidiferencial do punho[cite: 1] |

> **Nota sobre o punho (Eixos `I` e `J`):** As articulações 5 e 6 operam por meio de um mecanismo semidiferencial[cite: 1]. Movimentos de mesma magnitude e **mesmo sentido** em `I` e `J` acionam a **Articulação 6**; movimentos de mesma magnitude e **sentidos opostos** acionam a **Articulação 5**[cite: 1].

---

## 🚀 Inicialização e Operação do Manipulador

Para operar o robô físico via terminal serial (Pronterface, Arduino IDE Serial Monitor, PuTTY ou similar, configurado em **115200 bps** ou **250000 bps**, conforme definido no `Configuration.h`), siga rigorosamente a ordem abaixo:

### Passo 1: Verificação Física e Energização
1. Certifique-se de que não há obstruções mecânicas no espaço de trabalho e que nenhum cabo está tensionado ou enroscado nas engrenagens/correias[cite: 1].
2. Conecte o cabo USB do Arduino Mega ao computador.
3. Ligue a alimentação de **12 V** da fonte ATX (os drivers A4988 só energizam os motores quando os 12 V estão ativos)[cite: 1].
4. Abra o terminal serial e aguarde a mensagem de inicialização do Marlin (`echo:Marlin 2.1.2.8`).

### Passo 2: Referenciamento (*Homing*) dos Eixos Independentes (`X`, `Y`, `Z`, `K`)
Os eixos `X`, `Y`, `Z` (junto com `Z2`) e `K` possuem sensores ópticos de fim de curso com discos perfurados[cite: 1]. Envie o comando:

```gcode
G28 X Y Z K
```
* Aguarde cada articulação buscar o respectivo sensor óptico e recuar até estabilizar na posição zero de referência[cite: 1].

### Passo 3: Referenciamento Manual do Punho (`I` e `J`)
Como os motores `I` e `J` atuam de forma combinada no mecanismo semidiferencial, o referenciamento do punho é feito de modo incremental via terminal[cite: 1]:

1. Ative o modo de **coordenadas relativas**:
   ```gcode
   G91
   ```
2. Consulte o estado atual dos sensores de fim de curso para confirmar que o sensor do punho está aberto (`open`):
   ```gcode
   M119
   ```
3. Realize pequenos deslocamentos incrementais na Articulação 5 (movendo `I` e `J` em **sentidos opostos**) até acionar o sensor óptico do punho[cite: 1]. Exemplo de passo incremental de 5°:
   ```gcode
   G0 I5 J-5 F600
   ```
   *(Inverta os sinais para `I-5 J5` caso o punho esteja se afastando do sensor).*
4. A cada pequeno avanço, envie `M119` até que o status do sensor do punho mude para **`TRIGGERED`**.
5. Caso o punho seja rotacionado manualmente no eixo da Articulação 6, alinhe-o visualmente na posição neutra desejada.
6. Com o punho na posição de origem, defina a coordenada atual como zero absoluto de `I` e `J`:
   ```gcode
   G92 I0 J0
   ```

### Passo 4: Operação Normal
Com todas as articulações referenciadas:

1. **Para movimentar os eixos independentes (`X`, `Y`, `Z`, `K`):**
   Utilize **coordenadas absolutas** (`G90`)[cite: 1]. Exemplo:
   ```gcode
   G90
   G0 X30 Y-20 Z15 K45 F1000
   ```
2. **Para movimentar o punho (`I` e `J`):**
   Retorne para **coordenadas relativas** (`G91`) para enviar incrementos combinados sem perder a referência diferencial[cite: 1]:
   ```gcode
   G91
   G0 I15 J15 F800    ; Movimenta a Articulação 6 em 15° (mesmo sentido)
   G0 I-10 J10 F800   ; Movimenta a Articulação 5 em 10° (sentidos opostos)
   ```
3. **Finalização / Desligamento:**
   Antes de desligar a fonte de 12 V, conduza o braço para uma posição de repouso segura e apoiada, evitando quedas bruscas dos elos superiores por ação da gravidade.

---

## ⚠️ Atenção: Cuidados e Possíveis Problemas

* **Queda dos elos ao desenergizar:** Os motores de passo perdem o torque de retenção assim que a fonte de 12 V é desligada ou caso o comando `M84` (desabilitar motores) seja enviado. Sempre segure o braço ou leve-o à posição de descanso antes de cortar a energia.
* **Comandos em `I` e `J` no modo absoluto (`G90`):** Nunca envie comandos de movimento para `I` e `J` enquanto o Marlin estiver em modo absoluto (`G90`), pois o movimento isolado ou assimétrico desses eixos pode forçar mecanicamente o mecanismo semidiferencial do punho contra os batentes físicos[cite: 1]. Sempre mude para `G91` antes de mover `I` e `J`[cite: 1].
* **Falha de leitura nos sensores ópticos:** Antes de rodar `G28`, verifique com `M119` se nenhum sensor já está acusando `TRIGGERED` indevidamente (por sujeira, desalinhamento do disco ou mau contato no cabo). Se um sensor estiver travado em `TRIGGERED`, o eixo correspondente não se moverá ou recuará no sentido errado durante o *homing*.
* **Limites de software vs. Colisão mecânica:** Embora o Marlin possua limites angulares configurados (`min`/`max`), combinações extremas entre as articulações 2, 3 e 4 podem fazer com que o efetuador colida com a base ou com a bancada[cite: 1]. Teste trajetórias complexas previamente no ambiente do CoppeliaSim (`01_simulacao_python/`)[cite: 1].
* **Superaquecimento dos drivers A4988:** Os drivers operam com corrente ajustada nos trimpots (especialmente nos eixos `Z` e `Z2`, que sustentam o peso do braço). Mantenha as ventoinhas de refrigeração da eletrônica sempre ligadas durante a operação[cite: 1].
* **Erro de compilação do Marlin:** Caso precise recompilar o *firmware* em outra máquina, utilize o código já corrigido na pasta `05_firmware_marlin/` (que contém o ajuste na soma dos eixos rotacionais em `planner.cpp`)[cite: 1].

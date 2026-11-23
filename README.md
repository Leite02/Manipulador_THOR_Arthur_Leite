# Adaptação e Controle de Manipulador Robótico (Baseado no Projeto THOR)

Repositório complementar ao Trabalho de Conclusão de Curso (TCC) contendo o *firmware* adaptado, modelos mecânicos finais, lista de materiais e ambiente de simulação cinemática para um manipulador robótico de 6 graus de liberdade (6-DOF).

Este projeto toma como base o manipulador robótico **THOR** (desenvolvido por Angel L. M.), cujo repositório original está disponível em: [https://github.com/AngelLM/Thor](https://github.com/AngelLM/Thor). A partir dessa arquitetura de referência, foram realizadas adaptações mecânicas, eletrônicas e de *firmware* para atender aos requisitos e componentes disponíveis do protótipo.

---

## 📁 Estrutura do Repositório

* **`01_simulacao_python/`**: *Scripts* em Python (`main_movimento.py` e `teste_colisoes_coppelia.py`) para cálculo da cinemática direta (Denavit-Hartenberg), verificação de limites/altura do TCP e comunicação com o simulador.
* **`02_cena_coppelia/`**: Cena do ambiente virtual no CoppeliaSim EDU (`.ttt`) com a hierarquia de juntas (`junta1` a `junta6`), elos e detecção de colisão.
* **`03_modelos_stl/`**: Arquivos `.stl` utilizados na fabricação da versão final do protótipo (incluindo as adaptações estruturais e o redutor planetário 5:1).
* **`04_lista_materiais/`**: Lista completa de componentes mecânicos, motores, eletrônica e elementos de fixação utilizados na montagem.
* **`05_firmware_marlin/`**: Código-fonte completo do **Marlin 2.1.2.8** modificado (incluindo alterações em `Configuration.h`, `Configuration_adv.h`, `pins_RAMPS.h` e `planner.cpp`).

---

## ⚙️ Arquitetura de Hardware e Eixos

Partindo da proposta do projeto THOR original ([https://github.com/AngelLM/Thor](https://github.com/AngelLM/Thor)), o acionamento deste protótipo utiliza um **Arduino Mega 2560** acoplado a uma placa **RAMPS 1.4**, expandida com **dois módulos extensores** para controlar os **7 motores de passo** (*drivers* A4988) alimentados por uma fonte ATX de 12 V:

| Canal / Eixo no Marlin | G-code | Conexão Física | Articulação / Função |
| :--- | :--- | :--- | :--- |
| **`X`** | `X` | Slot `X` (RAMPS) | Articulação 1 (Base) |
| **`Y`** | `Y` | Slot `Y` (RAMPS) | Articulação 3 |
| **`Z` e `Z2`** | `Z` | Slots `Z` e `E1` (RAMPS) | Articulação 2 (acionamento duplo sincronizado) |
| **`K`** | `C` | Slot `E0` (RAMPS) | Articulação 4 (remapeada no `pins_RAMPS.h`) |
| **`I`** | `A` | Módulo Extensor 1 | Motor 1 do mecanismo semidiferencial do punho |
| **`J`** | `B` | Módulo Extensor 2 | Motor 2 do mecanismo semidiferencial do punho |

> **Nota sobre o punho (`A` e `B`, representando `I` e `J`):** As articulações 5 e 6 operam por meio de um mecanismo semidiferencial. Movimentos de mesma magnitude e **mesmo sentido** em `A` e `B` acionam a **Articulação 6**; movimentos de mesma magnitude e **sentidos opostos** acionam a **Articulação 5**.

---

## 🚀 Inicialização e Operação do Manipulador

Para operar o robô físico via terminal serial (Pronterface, Arduino IDE Serial Monitor ou similar), siga rigorosamente a sequência abaixo:

### Passo 1: Energização e Refrigeração
1. Verifique se o espaço de trabalho está livre e se nenhum cabo está preso nas polias ou engrenagens.
2. Conecte o **cabo USB** do Arduino Mega ao computador e abra o terminal serial.
3. Ligue a **fonte ATX de 12 V**. As ventoinhas ligadas diretamente à linha de 12 V para refrigeração da placa RAMPS e dos *drivers* entrarão em funcionamento imediatamente.
4. Ligue em sequência as ventoinhas conectadas às saídas **`D9`** e **`D10`** da RAMPS enviando os comandos no terminal:
   ```gcode
   M106 P0 S255    ; Liga a ventoinha conectada em D9
   M106 P1 S255    ; Liga a ventoinha conectada em D10
   ```
   *(Para desligá-las posteriormente, utilize `M107 P0` e `M107 P1`).*

### Passo 2: Referenciamento (*Homing*) dos Eixos Ópticos (`X`, `C`, `Y`, `Z`)
Os eixos `X`, `Y`, `Z` (junto com `Z2`) e `C` (`K`) utilizam **sensores ópticos** com discos perfurados: o ponto zero é detectado no instante em que a fenda permite a passagem da luz.

1. **Eixos `X` e `C` (`K`) — sem restrição:** Podem ser referenciados diretamente a partir de qualquer posição:
   ```gcode
   G28 X C
   ```
2. **Eixos `Y` e `Z` — com pré-posicionamento positivo:** Antes de chamar o *homing* de `Y` e `Z`, avance-os levemente no **sentido positivo** usando coordenadas relativas (`G91`) para garantir que saiam da região inferior de repouso e busquem a fenda do sensor corretamente:
   ```gcode
   G91
   G0 Y15 Z15 F800
   G28 Y Z
   ```

### Passo 3: Referenciamento Manual do Punho (`A` e `B`, representando `I` e `J`)
Como os motores do punho atuam em conjunto no mecanismo semidiferencial, o referenciamento é feito de forma incremental até o acionamento mecânico ("clique") da chave de fim de curso:

1. Certifique-se de que o terminal está em **coordenadas relativas** (`G91`):
   ```gcode
   G91
   ```
2. Envie incrementos combinados em sentidos opostos (`A` e `B`) até ouvir/detectar o **clique** do fim de curso do punho (e confirme com `M119` se desejar):
   ```gcode
   G0 A-5 B5 F600
   ```
   *(Repita o comando com passos menores, como `A-1 B1`, próximo ao limite até acionar a chave).*
3. Com o fim de curso acionado (e a Articulação 6 alinhada na posição neutra desejada), defina essa posição como origem zero do punho:
   ```gcode
   G92 A0 B0
   ```

### Passo 4: Operação Normal
Com todos os eixos referenciados:

* **Eixos independentes (`X`, `Y`, `Z`, `C`):** Alterne para **coordenadas absolutas (`G90`)** para enviar os ângulos desejados:
  ```gcode
  G90
  G0 X30 Y-20 Z15 C45 F1000
  ```
* **Punho (`A` e `B`):** Sempre alterne de volta para **coordenadas relativas (`G91`)** antes de movimentar o punho, enviando incrementos iguais no mesmo sentido (Articulação 6) ou em sentidos opostos (Articulação 5):
  ```gcode
  G91
  G0 A15 B15 F800    ; Movimenta a Articulação 6 em 15°
  G0 A-10 B10 F800   ; Movimenta a Articulação 5 em 10°
  ```
* **Acionamento do servo:** Para posicionar o servo motor (índice `P0`), utilize o comando `M280` informando o ângulo em `S`:
  ```gcode
  M280 P0 S{angulo} ; Exemplo: M280 P0 S90
  ```
* **Desligamento das ventoinhas auxiliares:** Ao encerrar o uso das saídas `D9` e `D10`, desligue-as com:
  ```gcode
  M107 P0
  M107 P1
  ```

---

## ⚠️ Atenção: Cuidados e Possíveis Problemas

* **Nunca mova `A` e `B` em modo absoluto (`G90`):** Sempre ative `G91` antes de enviar comandos para `A` e `B`. Comandos absolutos ou assimétricos nesses eixos podem forçar o mecanismo semidiferencial do punho contra os batentes físicos e danificar as engrenagens.
* **Não execute `G28 Y Z` direto do repouso:** Se o braço estiver totalmente abaixado (ângulo negativo), chamar `G28 Y Z` sem antes avançar no sentido positivo (`G91` $\rightarrow$ `G0 Y15 Z15`) pode fazer com que o disco óptico não cruze a fenda corretamente ou force o braço contra a estrutura.
* **Limites angulares do servo (`M280 P0 S{angulo}`):** Respeite os limites mecânicos e de curso do servo ao enviar o valor de `{angulo}` para evitar travamento ou sobrecarga no motor/efetuador.
* **Queda dos elos ao desligar os 12 V:** Ao desligar a fonte ATX ou enviar `M84`, os motores perdem o torque de retenção e o braço cede pela gravidade. Sempre conduza o manipulador para uma posição apoiada/segura antes de cortar a energia.
* **Refrigeração obrigatória dos *drivers*:** Nunca opere o robô por períodos prolongados sem ligar as ventoinhas da RAMPS e das saídas `D9`/`D10` (`M106 P0 S255` e `M106 P1 S255`), pois os *drivers* A4988 (especialmente `Z` e `Z2`) aquecem rapidamente sob carga.
* **Validação prévia no CoppeliaSim:** Antes de executar combinações extremas de ângulos no robô físico, simule a trajetória nos *scripts* da pasta `01_simulacao_python/` para evitar colisões entre o efetuador, os elos e a bancada.

---

## 📄 Licença

Este projeto toma como base o manipulador robótico **THOR** ([https://github.com/AngelLM/Thor](https://github.com/AngelLM/Thor)), licenciado sob a licença **Creative Commons Atribuição–CompartilhaIgual 4.0 Internacional (CC BY-SA 4.0)**. Você tem liberdade para utilizar, modificar e distribuir este projeto nos termos dessa licença, mantendo a devida atribuição e compartilhando contribuições ou adaptações sob a mesma licença. Consulte o arquivo `LICENSE` ou a página oficial em [https://creativecommons.org/licenses/by-sa/4.0/](https://creativecommons.org/licenses/by-sa/4.0/) para os detalhes completos.

# parametros.py
import numpy as np
NUM_JUNTAS = 6
# Dimensões em metros.
L1, L2, L3, L4 = 0.203, 0.160, 0.194, 0.113
# Tabela DH: [d, theta_offset em graus, a, alpha em radianos].
# O offset físico de J2 NÃO faz parte desta tabela.
dh_params = [
    [L1, 0,  0,  np.deg2rad(90)],
    [0,  0,  L2, 0],
    [0,  90, 0,  np.deg2rad(90)],
    [L3, 0,  0,  np.deg2rad(-90)],
    [0,  0,  0,  np.deg2rad(90)],
    [L4, 0,  0,  0],
]
# Conversão entre o zero físico e os ângulos das juntas DH/simulador.
OFFSETS_FISICO_DH = np.array(
    [0, 90, 0, 0, 0, 0], dtype=float
)
# Limites em graus, no referencial físico.
JOINT_LIMITS = np.array([
    [-180, 180],
    [-90, 90],
    [-90, 90],
    [-180, 180],
    [-90, 90],
    [-180, 180],
], dtype=float)

CAMINHOS_JUNTAS = [f"/junta{i}" for i in range(1, NUM_JUNTAS + 1)]
CAMINHO_TCP = "/TCP"
# art5 é intencionalmente excluída.
CAMINHOS_SHAPES = {
    "Base": "/baseCoppelia",
    "Art1": "/art1Coppelia",
    "Art2": "/art2Coppelia",
    "Art3": "/art3Coppelia",
    "Art4": "/art4Coppelia",
    "Efetuador": "/art6Coppelia",
    "Chao": "/Floor",
}
PARES_COLISAO = [
    ("Base", "Art2"),
    ("Base", "Art3"),
    ("Base", "Art4"),
    ("Base", "Efetuador"),
    ("Art1", "Art3"),
    ("Art1", "Art4"),
    ("Art1", "Efetuador"),
    ("Art2", "Art4"),
    ("Art2", "Efetuador"),
    ("Art3", "Efetuador"),
    ("Art1", "Chao"),
    ("Art2", "Chao"),
    ("Art3", "Chao"),
    ("Art4", "Chao"),
    ("Efetuador", "Chao"),
]
# Alturas no referencial da base.
ALTURA_CHAO_M = 0.0
MARGEM_TCP_M = 0.01
# Maior incremento angular por junta na amostragem do percurso.
# Isso não representa uma garantia de colisão contínua.
PASSO_VERIFICACAO_GRAUS = 2.0
DURACAO_MOVIMENTO_S = 2.5
PROPORCAO_ACELERACAO = 0.2
TOLERANCIA_JUNTAS_GRAUS = 0.25
DISTANCIA_SEGURANCA_M = 0.005
TIMEOUT_CHEGADA_S = 10.0
TEMPO_ESTABILIZACAO_S = 1.0
TEMPO_OBSERVACAO_TESTE_S = 1.0
# Critério para o relatório de posição da FK.
TOLERANCIA_FK_M = 0.001

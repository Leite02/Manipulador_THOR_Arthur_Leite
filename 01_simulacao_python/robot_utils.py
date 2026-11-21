# robot_utils.py
import time
from contextlib import contextmanager

import numpy as np
import coppeliasim_zmqremoteapi_client as coppelia

from cinematica_direta import vetor_juntas
from parametros import (
    CAMINHOS_JUNTAS, CAMINHOS_SHAPES, CAMINHO_TCP,
    DISTANCIA_SEGURANCA_M, NUM_JUNTAS, PARES_COLISAO,
    TEMPO_ESTABILIZACAO_S, TOLERANCIA_JUNTAS_GRAUS,
    TIMEOUT_CHEGADA_S,
)


def criar_conexao_zmq():
    print("[INFO] Conectando ao CoppeliaSim...")
    client = coppelia.RemoteAPIClient()
    sim = client.getObject("sim")
    print("[OK] Conectado.")
    return client, sim


def buscar_objetos(sim):
    juntas = [sim.getObject(caminho) for caminho in CAMINHOS_JUNTAS]

    # Diagnóstico: somente lê os limites, sem modificar a cena.
    ciclica, intervalo = sim.getJointInterval(juntas[4])
    minimo, amplitude = np.rad2deg(intervalo)

    if ciclica:
        print("[CONFIGURAÇÃO J5] Cíclica: True | Sem limites de intervalo.")
    else:
        print(
            f"[CONFIGURAÇÃO J5] Cíclica: False | "
            f"Mínimo: {minimo:.2f}° | "
            f"Máximo: {minimo + amplitude:.2f}°"
        )

    shapes = {
        nome: sim.getObject(caminho)
        for nome, caminho in CAMINHOS_SHAPES.items()
    }

    tcp = sim.getObject(CAMINHO_TCP)
    return juntas, shapes, tcp


@contextmanager
def sessao_simulacao():
    """
    Assume controle exclusivo de uma simulação inicialmente parada.
    A dinâmica avança somente nas chamadas a avancar_passo().
    """
    client, sim = criar_conexao_zmq()

    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError(
            "Pare a simulação antes de executar este programa."
        )

    juntas, shapes, tcp = buscar_objetos(sim)

    try:
        sim.setStepping(True)
        sim.startSimulation()
        avancar_por_tempo(sim, TEMPO_ESTABILIZACAO_S)
        yield client, sim, juntas, shapes, tcp

    finally:
        try:
            sim.stopSimulation()
        finally:
            sim.setStepping(False)


def avancar_passo(sim):
    """Avança um passo e limita a velocidade de exibição."""
    dt = float(sim.getSimulationTimeStep())

    if not np.isfinite(dt) or dt <= 0:
        raise RuntimeError("Passo de simulação inválido.")

    inicio = time.monotonic()
    sim.step()
    restante = dt - (time.monotonic() - inicio)

    if restante > 0:
        time.sleep(restante)


def avancar_por_tempo(sim, duracao, observar=None):
    """Duração em segundos de simulação."""
    if not np.isfinite(duracao) or duracao < 0:
        raise ValueError("A duração deve ser finita e não negativa.")

    inicio = sim.getSimulationTime()

    while sim.getSimulationTime() - inicio < duracao:
        avancar_passo(sim)

        if observar is not None:
            observar()


def ler_posicoes_rad(sim, juntas):
    return vetor_juntas([
        sim.getJointPosition(junta) for junta in juntas
    ])


def enviar_alvos_rad(sim, juntas, alvos_rad):
    alvos = vetor_juntas(alvos_rad)

    if len(juntas) != NUM_JUNTAS:
        raise ValueError("Quantidade de juntas incorreta.")

    for junta, alvo in zip(juntas, alvos):
        sim.setJointTargetPosition(junta, float(alvo))


def posicionar_juntas_rad(sim, juntas, posicoes_rad):
    """
    Reposiciona o modelo sem avançar a dinâmica.
    Usada somente na verificação geométrica do percurso.
    """
    posicoes = vetor_juntas(posicoes_rad)

    if len(juntas) != NUM_JUNTAS:
        raise ValueError("Quantidade de juntas incorreta.")

    for junta, posicao in zip(juntas, posicoes):
        sim.setJointPosition(junta, float(posicao))


def verificar_colisoes(
    sim, shapes, parar_na_primeira=False, margem=DISTANCIA_SEGURANCA_M
):
    colisoes = []

    for nome1, nome2 in PARES_COLISAO:
        retorno = sim.checkDistance(
            shapes[nome1], shapes[nome2], margem
        )
        resultado = retorno[0]

        if resultado < 0:
            raise RuntimeError(
                f"Falha na consulta de distância: {nome1} x {nome2}."
            )

        if resultado > 0:
            colisoes.append((nome1, nome2))

            if parar_na_primeira:
                break

    return colisoes


def aguardar_chegada(
    sim, juntas, destino_rad,
    tolerancia_graus=TOLERANCIA_JUNTAS_GRAUS,
    timeout=TIMEOUT_CHEGADA_S,
    observar=None,
):
    """
    Exige três leituras consecutivas dentro da tolerância.
    Timeout em segundos de simulação.
    Retorna: chegou, erros absolutos em graus.
    """
    destino = vetor_juntas(destino_rad)

    if not np.isfinite(tolerancia_graus) or tolerancia_graus <= 0:
        raise ValueError("A tolerância deve ser positiva.")

    if not np.isfinite(timeout) or timeout <= 0:
        raise ValueError("O timeout deve ser positivo.")

    inicio = sim.getSimulationTime()
    leituras_ok = 0

    while True:
        atual = ler_posicoes_rad(sim, juntas)
        erros = np.abs(np.rad2deg(destino - atual))

        if observar is not None:
            observar()

        if np.all(erros <= tolerancia_graus):
            leituras_ok += 1
        else:
            leituras_ok = 0

        if leituras_ok >= 3:
            return True, erros

        if sim.getSimulationTime() - inicio >= timeout:
            return False, erros

        avancar_passo(sim)

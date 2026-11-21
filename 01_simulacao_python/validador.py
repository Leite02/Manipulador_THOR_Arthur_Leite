# validador.py
import numpy as np

from cinematica_direta import (
    vetor_juntas, calcular_fk_fisico, calcular_fk_dh,
    converter_dh_para_fisico,
)
from parametros import (
    JOINT_LIMITS, ALTURA_CHAO_M, MARGEM_TCP_M,
    PASSO_VERIFICACAO_GRAUS, CAMINHO_TCP, TOLERANCIA_FK_M,
)
from robot_utils import (
    ler_posicoes_rad, posicionar_juntas_rad, verificar_colisoes,
)


def validar_limites_fisicos(angulos_fisicos):
    angulos = vetor_juntas(angulos_fisicos)

    for i, (angulo, limites) in enumerate(zip(angulos, JOINT_LIMITS)):
        minimo, maximo = limites

        if not minimo <= angulo <= maximo:
            print(
                f"[BLOQUEADO] J{i + 1}: {angulo:.2f}°. "
                f"Limites: {minimo:.1f}° a {maximo:.1f}°."
            )
            return False

    return True


def validar_altura_tcp(angulos_fisicos, margem=MARGEM_TCP_M):
    if not np.isfinite(margem) or margem < 0:
        raise ValueError("A margem deve ser finita e não negativa.")

    z_tcp = calcular_fk_fisico(angulos_fisicos)[2, 3]
    minimo = ALTURA_CHAO_M + margem

    if z_tcp < minimo:
        print(
            f"[BLOQUEADO] Z do TCP: {z_tcp:.4f} m. "
            f"Mínimo permitido: {minimo:.4f} m."
        )
        return False

    return True


def conferir_configuracao_prevista(
    sim, juntas, shapes, tcp, q_previsto_rad
):
    """
    Confirma se as juntas assumiram a configuração solicitada
    e se a posição do TCP é compatível com a FK.

    Esta checagem não valida individualmente a geometria de cada elo.
    """
    q_lido_rad = ler_posicoes_rad(sim, juntas)
    diferenca = q_lido_rad - q_previsto_rad

    # Diferença angular equivalente, considerando voltas completas.
    erro_juntas = np.abs(np.rad2deg(
        np.arctan2(np.sin(diferenca), np.cos(diferenca))
    ))

    if np.any(erro_juntas > 0.01):
        previsto_fisico = converter_dh_para_fisico(
            np.rad2deg(q_previsto_rad)
        )
        lido_fisico = converter_dh_para_fisico(
            np.rad2deg(q_lido_rad)
        )

        print("[BLOQUEADO] As juntas não assumiram a configuração prevista.")
        print(
            "   Solicitado físico (graus):",
            np.round(previsto_fisico, 4),
        )
        print(
            "   Observado físico (graus): ",
            np.round(lido_fisico, 4),
        )
        print(
            "   Erros por junta (graus):  ",
            np.round(erro_juntas, 4),
        )
        return False

    tcp_previsto = calcular_fk_dh(np.rad2deg(q_previsto_rad))[:3, 3]
    tcp_observado = np.asarray(
        sim.getObjectPosition(tcp, shapes["Base"]), dtype=float
    )

    if (
        tcp_observado.shape != (3,)
        or not np.all(np.isfinite(tcp_observado))
    ):
        raise RuntimeError("Leitura inválida da posição do TCP.")

    erro_tcp = np.linalg.norm(tcp_previsto - tcp_observado)

    if erro_tcp > TOLERANCIA_FK_M:
        print("[BLOQUEADO] A posição do TCP diverge da previsão por FK.")
        print("   TCP previsto:", np.round(tcp_previsto, 5))
        print("   TCP observado:", np.round(tcp_observado, 5))
        print(f"   Diferença: {erro_tcp:.6f} m")
        return False

    return True


def testar_trajetoria_livre(
    sim, juntas, shapes, angulos_dh_destino,
    passo_max_graus=PASSO_VERIFICACAO_GRAUS,
):
    """
    Verifica configurações amostradas do percurso antes do movimento.

    Os limites físicos são exigidos no destino. A posição inicial
    da cena pode estar fora deles.

    Deve ser chamada dentro de sessao_simulacao(), sem outro
    controlador avançando a simulação ou alterando as juntas.
    """
    if not np.isfinite(passo_max_graus) or passo_max_graus <= 0:
        raise ValueError("O passo angular deve ser positivo.")

    destino_dh = vetor_juntas(angulos_dh_destino)
    destino_fisico = converter_dh_para_fisico(destino_dh)

    if not validar_limites_fisicos(destino_fisico):
        return False

    destino_rad = np.deg2rad(destino_dh)
    inicio_rad = ler_posicoes_rad(sim, juntas)
    tcp = sim.getObject(CAMINHO_TCP)

    maior_deslocamento = np.max(
        np.abs(np.rad2deg(destino_rad - inicio_rad))
    )
    intervalos = max(
        1, int(np.ceil(maior_deslocamento / passo_max_graus))
    )

    print(f"[VERIFICAÇÃO] Consultando {intervalos + 1} configurações.")

    try:
        for passo in range(intervalos + 1):
            fracao = passo / intervalos
            q_rad = inicio_rad + fracao * (destino_rad - inicio_rad)
            q_fisico = converter_dh_para_fisico(np.rad2deg(q_rad))

            if not validar_altura_tcp(q_fisico):
                print(f"   Amostra em {100 * fracao:.1f}% do percurso.")
                return False

            posicionar_juntas_rad(sim, juntas, q_rad)

            if not conferir_configuracao_prevista(
                sim, juntas, shapes, tcp, q_rad
            ):
                print(f"   Amostra em {100 * fracao:.1f}% do percurso.")
                return False

            colisoes = verificar_colisoes(
                sim, shapes, parar_na_primeira=True
            )

            if colisoes:
                nome1, nome2 = colisoes[0]
                print(
                    f"[BLOQUEADO] Colisão em {100 * fracao:.1f}%: "
                    f"{nome1} x {nome2}."
                )
                return False

    finally:
        # Tenta restaurar todas as juntas mesmo se uma chamada falhar.
        erros_restauracao = []

        for junta, posicao in zip(juntas, inicio_rad):
            try:
                sim.setJointPosition(junta, float(posicao))
            except Exception as erro:
                erros_restauracao.append(str(erro))

        if erros_restauracao:
            raise RuntimeError(
                "Não foi possível restaurar todas as juntas: "
                + "; ".join(erros_restauracao)
            )

        # Confirma que a previsão não deixou as juntas deslocadas.
        restaurado_rad = ler_posicoes_rad(sim, juntas)
        diferenca = restaurado_rad - inicio_rad
        erros = np.abs(np.rad2deg(
            np.arctan2(np.sin(diferenca), np.cos(diferenca))
        ))

        if np.any(erros > 0.01):
            raise RuntimeError(
                "A restauração das posições das juntas não foi confirmada. "
                f"Erros em graus: {np.round(erros, 4)}"
            )

    print("[OK] Nenhuma colisão detectada nas amostras consultadas.")
    return True

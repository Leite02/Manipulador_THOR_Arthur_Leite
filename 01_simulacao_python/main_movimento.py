# main_movimento.py
import numpy as np

from cinematica_direta import (
    vetor_juntas, converter_fisico_para_dh, converter_dh_para_fisico,
)
from parametros import (
    DURACAO_MOVIMENTO_S, PROPORCAO_ACELERACAO,
    TOLERANCIA_JUNTAS_GRAUS,
)
from robot_utils import (
    sessao_simulacao, ler_posicoes_rad, enviar_alvos_rad,
    avancar_passo, avancar_por_tempo, aguardar_chegada,
    verificar_colisoes,
)
from validador import (
    validar_limites_fisicos, validar_altura_tcp,
)


class ColisaoDetectada(RuntimeError):
    """Interrompe a execução ao detectar colisão na configuração observada."""


def conferir_colisoes_observadas(sim, juntas, shapes, etapa):
    colisoes = verificar_colisoes(sim, shapes)

    if not colisoes:
        return

    q_dh = np.rad2deg(ler_posicoes_rad(sim, juntas))
    q_fisico = converter_dh_para_fisico(q_dh)

    print(f"\n[COLISÃO DETECTADA] Etapa: {etapa}")

    for nome1, nome2 in colisoes:
        print(f"   {nome1} x {nome2}")

    print("   Ângulos físicos medidos:", np.round(q_fisico, 4))

    raise ColisaoDetectada(
        "Nenhum novo passo de simulação será executado."
    )


def fator_trapezoidal(t, proporcao_aceleracao):
    """Posição normalizada para um perfil trapezoidal de velocidade."""
    ta = proporcao_aceleracao
    c = 1.0 / (1.0 - ta)

    if t <= ta:
        return c * t**2 / (2.0 * ta)

    if t <= 1.0 - ta:
        return c * (t - ta / 2.0)

    return 1.0 - c * (1.0 - t)**2 / (2.0 * ta)


def mover_suavemente(
    sim, juntas, shapes, angulos_dh_destino,
    tempo_total=DURACAO_MOVIMENTO_S,
    proporcao_aceleracao=PROPORCAO_ACELERACAO,
    verificar_colisao=True,
):
    if not np.isfinite(tempo_total) or tempo_total <= 0:
        raise ValueError("O tempo de movimento deve ser positivo.")

    if (
        not np.isfinite(proporcao_aceleracao)
        or not 0 < proporcao_aceleracao <= 0.5
    ):
        raise ValueError(
            "A proporção de aceleração deve estar entre 0 e 0,5, "
            "excluindo zero."
        )

    inicio = ler_posicoes_rad(sim, juntas)
    destino = np.deg2rad(vetor_juntas(angulos_dh_destino))
    dt = float(sim.getSimulationTimeStep())

    if not np.isfinite(dt) or dt <= 0:
        raise RuntimeError("Passo de simulação inválido.")

    passos = max(1, int(np.ceil(tempo_total / dt)))

    if verificar_colisao:
        conferir_colisoes_observadas(
            sim, juntas, shapes, "antes do movimento"
        )

    print("[AÇÃO] Executando movimento com perfil trapezoidal.")

    for passo in range(1, passos + 1):
        t = passo / passos
        s = fator_trapezoidal(t, proporcao_aceleracao)
        alvo = inicio + s * (destino - inicio)

        enviar_alvos_rad(sim, juntas, alvo)
        avancar_passo(sim)

        if verificar_colisao:
            conferir_colisoes_observadas(
                sim, juntas, shapes,
                f"execução do perfil: passo {passo}/{passos}",
            )

    def observar_chegada():
        if verificar_colisao:
            conferir_colisoes_observadas(
                sim, juntas, shapes, "espera pela chegada"
            )

    chegou, erros = aguardar_chegada(
        sim, juntas, destino, observar=observar_chegada
    )

    if not chegou:
        print("[AVISO] Tempo máximo de chegada excedido.")
        print("Erros por junta, em graus:", np.round(erros, 3))
        enviar_alvos_rad(sim, juntas, ler_posicoes_rad(sim, juntas))
        return False

    def observar_final():
        if verificar_colisao:
            conferir_colisoes_observadas(
                sim, juntas, shapes, "observação após a chegada"
            )

    avancar_por_tempo(sim, 1.0, observar=observar_final)

    # Confirma novamente após o período adicional de observação.
    erros_finais = np.abs(
        np.rad2deg(destino - ler_posicoes_rad(sim, juntas))
    )

    if np.any(erros_finais > TOLERANCIA_JUNTAS_GRAUS):
        print("[AVISO] O robô saiu da tolerância após a chegada.")
        print("Erros por junta, em graus:", np.round(erros_finais, 3))
        enviar_alvos_rad(sim, juntas, ler_posicoes_rad(sim, juntas))
        return False

    print("[OK] Chegada confirmada dentro da tolerância.")
    print("[OK] Nenhuma colisão detectada nas consultas da execução.")
    return True


def main():
    print("=" * 64)
    print("CONTROLE POR ÂNGULOS FÍSICOS ABSOLUTOS")
    print("Exemplo: 0 30 -20 0 15 0")
    print("Digite q para sair.")
    print("=" * 64)

    try:
        with sessao_simulacao() as (_, sim, juntas, shapes, _tcp):
            while True:
                entrada = input("\nSeis ângulos físicos: ").strip()

                if entrada.lower() == "q":
                    break

                try:
                    angulos_fisicos = vetor_juntas(
                        [float(valor) for valor in entrada.split()]
                    )
                except ValueError as erro:
                    print(f"[ENTRADA INVÁLIDA] {erro}")
                    continue

                if not validar_limites_fisicos(angulos_fisicos):
                    continue

                if not validar_altura_tcp(angulos_fisicos):
                    continue

                posicao_anterior_dh = np.rad2deg(
                    ler_posicoes_rad(sim, juntas)
                )

                try:
                    conferir_colisoes_observadas(
                        sim, juntas, shapes, "antes do movimento"
                    )

                    destino_dh = converter_fisico_para_dh(angulos_fisicos)

                    mover_suavemente(
                        sim, juntas, shapes, destino_dh
                    )

                except ColisaoDetectada as erro:
                    # Trava os motores imediatamente no ponto onde parou.
                    enviar_alvos_rad(
                        sim, juntas, ler_posicoes_rad(sim, juntas)
                    )

                    print(f"[INTERROMPIDO] {erro}")
                    print(
                        "A cena ficará sem avançar para você "
                        "inspecionar a configuração."
                    )
                    escolha = input(
                        "Pressione Enter para voltar à configuração anterior "
                        "ou digite q para encerrar: "
                    ).strip().lower()

                    if escolha == "q":
                        break

                    print("[RECUO] Retornando à configuração anterior...")
                    try:
                        voltou = mover_suavemente(
                            sim, juntas, shapes,
                            posicao_anterior_dh,
                            verificar_colisao=False,
                        )
                        if voltou:
                            print("[OK] Robô retornou à posição segura.")
                        else:
                            print(
                                "[AVISO] Não foi possível estabilizar "
                                "na posição anterior."
                            )
                    except Exception as erro_recuo:
                        print(f"[ERRO CRÍTICO NO RECUO] {erro_recuo}")
                        break

    except (KeyboardInterrupt, EOFError):
        print("\n[INFO] Encerramento solicitado.")

    except Exception as erro:
        print(f"\n[ERRO] Execução interrompida: {erro}")

    finally:
        print("[INFO] Programa encerrado.")


if __name__ == "__main__":
    main()

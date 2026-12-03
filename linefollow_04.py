#!/usr/bin/env pybricks-micropython
from pybricks.ev3devices import Motor, ColorSensor #pyright: ignore[reportMissingImports]
from pybricks.parameters import Port, Button #pyright: ignore[reportMissingImports]
from pybricks.tools import wait, StopWatch #pyright: ignore[reportMissingImports]
from pybricks.hubs import EV3Brick #pyright: ignore[reportMissingImports]
from pybricks.media.ev3dev import Font #pyright: ignore[reportMissingImports]

ev3 = EV3Brick()
ev3.screen.clear()
try:
    ev3.screen.set_font(Font(size=14, bold=True))
except Exception:
    pass

#variaveis dos componentes
motor_esquerda = Motor(Port.A)
motor_direita = Motor(Port.B)
sensor_esquerda = ColorSensor(Port.S2)
sensor_direita = ColorSensor(Port.S1)

#parametros de velocidade e controle
velocidade_base = 100 #potencia base (%) ajustavel no menu

#compensacao do motor direito (1.0 = sem compensacao)
#ATENCAO: esse fator e um TETO para o motor direito. Com 0.7 ele nunca passa
#de 70%, entao subir a velocidade_base acima de ~80 quase nao muda nada
fator_motor_dir = 1.0

#parametros do PID (kp, ki, kd)
#obs: com as leituras normalizadas (0-100) o kp util fica entre 0.6 e 1.0
kp = 0.55
ki = 0
kd = 5.5
limite_integral = 100.0 #anti-windup da integral

#calibracao dos sensores (MEDIR e trocar pelos seus valores)
#min = leitura no preto, max = leitura no branco de cada sensor
min_e, max_e = 7, 47
min_d, max_d = 7, 44

#limitadores da correcao
limite_correcao = 70 #correcao maxima (evita girar no lugar)
passo_max = 15 #quanto a correcao pode mudar por loop (slew rate)

#reducao de velocidade quando a correcao e grande
kv = 0.15 #quanto de velocidade perde por ponto de correcao
v_min_curva = 65 #velocidade minima durante correcoes fortes

#parametros de leitura da pista (escala normalizada 0-100)
limiar_preto = 18 #reflexao normalizada <= limiar_preto conta como preto
tempo_cruzamento_ms = 350 #tempo maximo ignorando o PID no cruzamento
periodo_loop_ms = 3 #periodo do loop de controle
mascara_botao = 31 #checa o botao a cada 32 loops

#parametros do menu
modo_pid = 0
modo_velocidade = 1
passo_kp = 0.05 #passo do kp
passo_kd = 0.5 #passo do kd
passo_velocidade = 5
velocidade_maxima = 100
velocidade_minima = 15
tempo_segurar_ms = 500 #tempo segurando o botao central para trocar de modo
atraso_botao_ms = 180 #evita repeticao rapida ao segurar o botao

def desenhar_tela(modo):
    ev3.screen.clear()
    ev3.screen.draw_text(4, 4, "=== PID EV3 v03 ===")

    seta_kp = ">" if modo == modo_pid else " "
    seta_kd = ">" if modo == modo_pid else " "
    seta_vel = ">" if modo == modo_velocidade else " "

    ev3.screen.draw_text(4, 26, "{}KP: {:.2f} (Cim/Bai)".format(seta_kp, kp))
    ev3.screen.draw_text(4, 46, "{}KD: {:.2f} (Dir/Esq)".format(seta_kd, kd))
    ev3.screen.draw_text(4, 66, "{}VEL: {}%".format(seta_vel, velocidade_base))

    if modo == modo_pid:
        ev3.screen.draw_text(4, 90, "[MEIO] Largar/Parar")
        ev3.screen.draw_text(4, 108, "[SEG.MEIO] Mudar VEL")
    else:
        ev3.screen.draw_text(4, 90, "Cim/Bai: VEL +-5")
        ev3.screen.draw_text(4, 108, "[MEIO] Voltar PID")

def esperar_soltar():
    while ev3.buttons.pressed():
        wait(20)
    wait(50)

def parar_motores():
    motor_esquerda.brake()
    motor_direita.brake()

#obs: o loop principal fica inline de proposito (sem chamar funcoes por ciclo)
#para manter o periodo de ~3 ms
def seguir_linha(v_base, kp, kd, ki, preto, cruz_ms):
    #aliases locais para leitura mais rapida dentro do loop
    ler_esq = sensor_esquerda.reflection
    ler_dir = sensor_direita.reflection
    dc_esq = motor_esquerda.dc
    dc_dir = motor_direita.dc
    ler_botoes = ev3.buttons.pressed
    botao_central = Button.CENTER
    relogio = StopWatch()
    tempo = relogio.time

    lim_integral = limite_integral
    periodo = periodo_loop_ms
    mascara = mascara_botao

    #calibracao pre-calculada (evita divisao dentro do loop)
    c_min_e = min_e
    c_min_d = min_d
    esc_e = 100.0 / (max_e - min_e)
    esc_d = 100.0 / (max_d - min_d)

    #limitadores
    lim_corr = limite_correcao
    p_max = passo_max
    k_vel = kv
    fator_dir = fator_motor_dir
    #o piso de velocidade nunca pode ser maior que a propria velocidade base
    v_piso = v_min_curva if v_min_curva < v_base else v_base

    #estado do controle
    erro_anterior = (ler_esq() - c_min_e) * esc_e - (ler_dir() - c_min_d) * esc_d
    integral = 0.0
    derivada = 0.0
    correcao_anterior = 0.0

    #estado do cruzamento (os dois sensores no preto)
    em_cruzamento = False
    t_cruzamento = 0

    #cache dos ultimos comandos enviados aos motores (evita reenviar o mesmo valor)
    ultimo_esq = 999
    ultimo_dir = 999

    loops = 0
    t_proximo = tempo()

    try:
        while True:
            #espera o proximo ciclo
            agora = tempo()
            if agora < t_proximo:
                if t_proximo - agora > 1:
                    wait(1)
                continue
            t_proximo = agora + periodo

            #botao central encerra o seguidor
            if (loops & mascara) == 0 and botao_central in ler_botoes():
                break

            #leitura dos sensores (normalizada e limitada 0-100)
            le = (ler_esq() - c_min_e) * esc_e
            if le > 100.0:
                le = 100.0
            elif le < 0.0:
                le = 0.0
            ld = (ler_dir() - c_min_d) * esc_d
            if ld > 100.0:
                ld = 100.0
            elif ld < 0.0:
                ld = 0.0

            #calculo do erro
            if le <= preto and ld <= preto:
                #cruzamento: ambos no preto, ignora o PID
                em_cruzamento = True
                t_cruzamento = agora
                erro = 0
                derivada = 0.0
                integral = 0.0
                erro_anterior = 0
                correcao_anterior = 0.0

            elif em_cruzamento:
                if (le > preto and ld > preto) or (agora - t_cruzamento > cruz_ms):
                    #saiu do cruzamento (ou estourou o tempo), retoma o PID
                    em_cruzamento = False
                    erro = le - ld
                    derivada = 0.0
                    integral = 0.0
                    erro_anterior = erro
                    correcao_anterior = 0.0
                else:
                    #ainda cruzando
                    erro = 0
                    derivada = 0.0
                    integral = 0.0
                    erro_anterior = 0
                    correcao_anterior = 0.0

            else:
                #seguindo a linha normalmente
                erro = le - ld
                derivada = 0.65 * (erro - erro_anterior) + 0.35 * derivada
                erro_anterior = erro
                if ki != 0.0:
                    integral += erro
                    if integral > lim_integral:
                        integral = lim_integral
                    elif integral < -lim_integral:
                        integral = -lim_integral

            #formula do PID
            correcao = kp * erro + kd * derivada + ki * integral

            #limita a correcao
            if correcao > lim_corr:
                correcao = lim_corr
            elif correcao < -lim_corr:
                correcao = -lim_corr

            #limita a variacao da correcao por loop (slew rate)
            dif = correcao - correcao_anterior
            if dif > p_max:
                correcao = correcao_anterior + p_max
            elif dif < -p_max:
                correcao = correcao_anterior - p_max
            correcao_anterior = correcao

            #reduz a velocidade quando a correcao e grande
            abs_corr = correcao if correcao >= 0 else -correcao
            v_atual = v_base - k_vel * abs_corr
            if v_atual < v_piso:
                v_atual = v_piso

            potencia_esq = v_atual + correcao
            potencia_dir = v_atual - correcao

            #redistribui o excedente quando um motor passa de 100%
            if potencia_esq > 100.0:
                potencia_dir -= potencia_esq - 100.0
                potencia_esq = 100.0
            elif potencia_dir > 100.0:
                potencia_esq -= potencia_dir - 100.0
                potencia_dir = 100.0

            #limita as potencias entre -100 e 100
            if potencia_esq > 100.0:
                potencia_esq = 100.0
            elif potencia_esq < -100.0:
                potencia_esq = -100.0
            if potencia_dir > 100.0:
                potencia_dir = 100.0
            elif potencia_dir < -100.0:
                potencia_dir = -100.0

            esq_int = int(potencia_esq)
            dir_int = int(potencia_dir * fator_dir)

            #so envia ao motor se o valor mudou
            if esq_int != ultimo_esq:
                dc_esq(esq_int)
                ultimo_esq = esq_int
            if dir_int != ultimo_dir:
                dc_dir(dir_int)
                ultimo_dir = dir_int

            loops += 1
    finally:
        parar_motores()

#-------------------- menu --------------------
def processar_modo_pid(botoes):
    global kp, kd, modo

    if Button.UP in botoes:
        kp = round(kp + passo_kp, 2)
        ev3.speaker.beep(1000, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.DOWN in botoes:
        kp = max(0.0, round(kp - passo_kp, 2))
        ev3.speaker.beep(700, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.RIGHT in botoes:
        kd = round(kd + passo_kd, 2)
        ev3.speaker.beep(1100, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.LEFT in botoes:
        kd = max(0.0, round(kd - passo_kd, 2))
        ev3.speaker.beep(600, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.CENTER in botoes:
        #segurar = muda para o modo de velocidade, clique curto = larga o robo
        cronometro_botao = StopWatch()
        while Button.CENTER in ev3.buttons.pressed():
            if cronometro_botao.time() >= tempo_segurar_ms:
                modo = modo_velocidade
                ev3.speaker.beep(900, 60)
                desenhar_tela(modo)
                esperar_soltar()
                break
            wait(20)

        if modo == modo_pid:
            ev3.speaker.beep(1400, 60)
            wait(300)
            seguir_linha(velocidade_base, kp, kd, ki, limiar_preto, tempo_cruzamento_ms)
            ev3.speaker.beep(500, 80)
            esperar_soltar()
            desenhar_tela(modo)

def processar_modo_velocidade(botoes):
    global velocidade_base, modo

    if Button.UP in botoes:
        velocidade_base = min(velocidade_maxima, velocidade_base + passo_velocidade)
        ev3.speaker.beep(1200, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.DOWN in botoes:
        velocidade_base = max(velocidade_minima, velocidade_base - passo_velocidade)
        ev3.speaker.beep(600, 30)
        desenhar_tela(modo)
        wait(atraso_botao_ms)

    elif Button.CENTER in botoes:
        esperar_soltar()
        modo = modo_pid
        ev3.speaker.beep(900, 40)
        desenhar_tela(modo)

#-------------------- programa principal --------------------
modo = modo_pid
desenhar_tela(modo)

try:
    while True:
        botoes = ev3.buttons.pressed()

        if modo == modo_pid:
            processar_modo_pid(botoes)
        else:
            processar_modo_velocidade(botoes)

        wait(20)
finally:
    parar_motores()

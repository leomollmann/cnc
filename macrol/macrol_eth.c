/******************************************************************************
 * macrol_eth.c - Componente HAL realtime do LinuxCNC para a placa Macrol SDETH
 * ---------------------------------------------------------------------------
 * Conversa com o firmware da placa (STM32F429) pelo protocolo UDP definido em
 * Core/Inc/remora_protocol.h. Este arquivo e o ESPELHO do lado PC daquele
 * contrato: qualquer mudanca nas constantes RM_* precisa ser feita nos dois.
 *
 * CONTRATO v2 - mapa de I/O alinhado ao pinout real da SDETH:
 *   4 saidas digitais  : Rele 1 (PG14), Rele 2 (PD13), NPN 1 (PF0), NPN 2 (PF1)
 *   10 entradas        : 8 padrao (PD5,PD6,PD7,PG9,PD12,PE3,PE4,PE5)
 *                        + 2 optoacopladas de expansao (PF2, PF3)
 *   1 saida analogica  : PWM do spindle (PE6/TIM9_CH2)
 *   1 entrada analogica: reservada (PC0, tensao de arco do plasma - futura)
 *
 * POLARIDADE DAS ENTRADAS: as 10 sao ATIVO BAIXO por construcao - resistor de
 * pull-up e transistor NPN fechando o pino contra o GND quando o sensor
 * aciona. O firmware manda o nivel eletrico cru; este componente inverte por
 * padrao (in_invert = 1 em todas), entao o pino HAL macrol.input.N vale 1
 * QUANDO O SENSOR ESTA ACIONADO - que e o que joint.N.home-sw-in,
 * motion.probe-input e companhia esperam. O nivel eletrico cru continua
 * observavel em macrol.input-raw, para diagnostico.
 *
 * O layout binario dos pacotes e igual ao da v1; so o SIGNIFICADO dos bits de
 * I/O mudou. Firmware v1 com componente v2 conversaria sem erro nenhum e
 * acionaria o pino errado - por isso o componente consulta GET_INFO na porta
 * 7000 e RECUSA carregar contra firmware de major diferente.
 *
 * MODELO DE OPERACAO (identico ao que o remora_bench.py valida em bancada):
 *   A cada ciclo do servo thread (tipicamente 1 ms):
 *     1. Envia WRITE (64 B) com frequencias, enables, saidas e setpoints
 *     2. Envia READ  (4 B) pedindo o feedback
 *     3. Coleta as duas respostas (ACK 4 B + DATA 64 B) dentro de um prazo
 *   Os dois datagramas sao disparados em sequencia SEM esperar entre eles
 *   (pipeline), o que corta pela metade a latencia comparado a duas
 *   transacoes serializadas. As respostas sao distinguidas pelo magic number
 *   do header, entao a ordem de chegada nao importa.
 *
 * REQUISITO: LinuxCNC compilado como "uspace" (preempt-rt). Componentes
 * realtime em uspace rodam como threads de prioridade RT em espaco de
 * usuario, onde sockets BSD sao legais. RTAI (kernel modules) NAO e
 * suportado - nao ha socket utilizavel no contexto de modulo.
 *
 * BUILD:  halcompile --install macrol_eth.c
 * USO:    loadrt macrol_eth ip=192.168.0.10
 *         addf macrol.update servo-thread
 *
 * LICENCA: GPL. Este componente linka contra a HAL do LinuxCNC (GPL). O
 * firmware da placa e um programa separado que se comunica por rede - a
 * GPL deste arquivo nao se propaga para ele.
 *****************************************************************************/

/* ppoll(). O Makefile.modinc do LinuxCNC ja passa -D_GNU_SOURCE na linha de
 * comando; sem a guarda, o compilador avisa "redefined" a cada build. */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include "rtapi.h"
#include "rtapi_app.h"
#include "rtapi_string.h"
#include "rtapi_math.h"
#include "hal.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>

MODULE_AUTHOR("Macrol - Eng. Lucas Michel");
MODULE_DESCRIPTION("Interface ethernet Macrol SDETH para LinuxCNC");
MODULE_LICENSE("GPL");

/* ==========================================================================
 * ESPELHO DE remora_protocol.h - MANTER SINCRONIZADO COM O FIRMWARE
 * ========================================================================== */
#define RM_PROTO_VERSION    2

#define RM_JOINTS           4
#define RM_VARIABLES        2
#define RM_BUFFER_SIZE      64
#define RM_UDP_PORT         27181
#define RM_SVC_PORT         7000

/* Saidas digitais: bits 0..7 padrao, bits 8..31 expansao (IDC 16 pinos) */
#define RM_OUT_RELE1        0
#define RM_OUT_RELE2        1
#define RM_OUT_NPN1         8
#define RM_OUT_NPN2         9
#define RM_OUT_COUNT        4

/* Entradas digitais: bits 0..15 padrao, bits 16..31 expansao */
#define RM_IN_1_PROBE       0
#define RM_IN_2             1
#define RM_IN_3             2
#define RM_IN_4             3
#define RM_IN_5             4
#define RM_IN_6             5
#define RM_IN_7             6
#define RM_IN_8             7
#define RM_IN_OPTO1         16
#define RM_IN_OPTO2         17
#define RM_IN_COUNT         10

#define RM_SP_SPINDLE       0
#define RM_PV_ARC_VOLTAGE   0

#define RM_HDR_READ         0x72656164   /* "read" PC  -> placa */
#define RM_HDR_WRITE        0x77726974   /* "writ" PC  -> placa */
#define RM_HDR_DATA         0x64617461   /* "data" placa -> PC  */
#define RM_HDR_ACK          0x61636b6e   /* "ackn" placa -> PC  */
#define RM_HDR_ERR          0x6572726f   /* "erro" placa -> PC  */
#define RM_HDR_ESTOP        0x65737470   /* "estp" placa -> PC  */

#define RM_STEPBIT          22
#define RM_FB_SCALE         (1u << RM_STEPBIT)   /* contagens por passo */

/* Teto imposto pelo firmware (timer.c). Comandar acima disso faz a placa
 * truncar em silencio -> erro de seguimento inexplicavel. O default do
 * componente fica abaixo, com margem. */
#define RM_FW_MAX_FREQ      120000.0

/* ==========================================================================
 * PACOTES - layout byte a byte identico ao firmware (little-endian, packed)
 * ========================================================================== */
#pragma pack(push, 1)

typedef struct {
    int32_t  header;
    int32_t  jointFreqCmd[RM_JOINTS];
    float    setPoint[RM_VARIABLES];
    uint8_t  jointEnable;
    uint32_t outputs;
    uint8_t  spare0;
} rm_cmd_fields_t;

typedef struct {
    int32_t  header;
    int32_t  jointFeedback[RM_JOINTS];
    float    processVariable[RM_VARIABLES];
    uint32_t inputs;
    uint16_t NVMPGinputs;
} rm_fb_fields_t;

#pragma pack(pop)

/* Buffers do tamanho fixo do datagrama; os campos ocupam so o inicio e o
 * resto vai zerado, exatamente como o pkt.ljust(64) do remora_bench.py */
typedef union { uint8_t raw[RM_BUFFER_SIZE]; rm_cmd_fields_t f; } rm_cmd_pkt_t;
typedef union { uint8_t raw[RM_BUFFER_SIZE]; rm_fb_fields_t  f; } rm_fb_pkt_t;

/* Falha de compilacao se o layout divergir do contrato do firmware */
_Static_assert(sizeof(rm_cmd_fields_t) == 34, "layout do WRITE divergiu");
_Static_assert(sizeof(rm_fb_fields_t)  == 34, "layout do DATA divergiu");
_Static_assert(sizeof(rm_cmd_pkt_t) == RM_BUFFER_SIZE, "cmd != BUFFER_SIZE");
_Static_assert(sizeof(rm_fb_pkt_t)  == RM_BUFFER_SIZE, "fb  != BUFFER_SIZE");

/* ==========================================================================
 * TABELAS DE I/O - bit do protocolo <-> nome do pino HAL
 *
 * O nome do pino e a FUNCAO impressa na placa, nao um indice. Um instalador
 * que nunca programou consegue ligar "macrol.rele.1" sem consultar tabela
 * nenhuma - que e todo o objetivo da interface.
 * ========================================================================== */
typedef struct { uint8_t bit; const char *name; } io_entry_t;

static const io_entry_t out_tab[RM_OUT_COUNT] = {
    { RM_OUT_RELE1, "macrol.rele.1" },   /* PG14 - saida a rele, padrao   */
    { RM_OUT_RELE2, "macrol.rele.2" },   /* PD13 - saida a rele, padrao   */
    { RM_OUT_NPN1,  "macrol.npn.1"  },   /* PF0  - saida NPN, expansao    */
    { RM_OUT_NPN2,  "macrol.npn.2"  },   /* PF1  - saida NPN, expansao    */
};

static const io_entry_t in_tab[RM_IN_COUNT] = {
    { RM_IN_1_PROBE, "macrol.input.1" }, /* PD5  - Input 1 / PROBE        */
    { RM_IN_2,       "macrol.input.2" }, /* PD6                           */
    { RM_IN_3,       "macrol.input.3" }, /* PD7                           */
    { RM_IN_4,       "macrol.input.4" }, /* PG9                           */
    { RM_IN_5,       "macrol.input.5" }, /* PD12                          */
    { RM_IN_6,       "macrol.input.6" }, /* PE3                           */
    { RM_IN_7,       "macrol.input.7" }, /* PE4                           */
    { RM_IN_8,       "macrol.input.8" }, /* PE5                           */
    { RM_IN_OPTO1,   "macrol.opto.1"  }, /* PF2 - opto, ativo baixo (exp.)*/
    { RM_IN_OPTO2,   "macrol.opto.2"  }, /* PF3 - opto, ativo baixo (exp.)*/
};

/* ==========================================================================
 * PARAMETROS DE MODULO (linha do loadrt)
 * ========================================================================== */
static char *ip = "192.168.0.10";
RTAPI_MP_STRING(ip, "Endereco IP da placa Macrol SDETH");

static int timeout_us = 400;
RTAPI_MP_INT(timeout_us, "Prazo total para coletar as respostas, em us");

static int tolerance = 5;
RTAPI_MP_INT(tolerance, "Ciclos sem resposta tolerados antes de derrubar o status");

static int skip_version_check = 0;
RTAPI_MP_INT(skip_version_check, "1 = nao conferir a versao do firmware (PERIGOSO)");

/* ==========================================================================
 * ESTRUTURA DE PINOS HAL (memoria compartilhada - hal_malloc)
 * ========================================================================== */
typedef struct {
    /* --- controle geral --------------------------------------------------- */
    hal_bit_t   *enable;        /* IN : habilita o envio de comandos          */
    hal_bit_t   *status;        /* OUT: 1 = link com a placa saudavel         */
    hal_bit_t   *board_estop;   /* OUT: 1 = placa respondeu "estp"            */
    hal_u32_t   *no_response;   /* OUT: contador de ciclos sem DATA           */
    hal_u32_t   *packet_error;  /* OUT: contador de pacotes malformados       */
    hal_u32_t   *rtt_us;        /* OUT: latencia da ultima transacao (us)     */
    hal_u32_t   *serial;        /* OUT: numero de serie lido da placa         */
    hal_u32_t   *input_raw;     /* OUT: bitmask eletrico cru das entradas     */

    /* --- por junta -------------------------------------------------------- */
    hal_bit_t   *joint_enable[RM_JOINTS];   /* IN : amp-enable da junta       */
    hal_float_t *joint_pos_cmd[RM_JOINTS];  /* IN : posicao comandada (un.)   */
    hal_float_t *joint_pos_fb[RM_JOINTS];   /* OUT: posicao real (un.)        */
    hal_float_t *joint_vel_fb[RM_JOINTS];   /* OUT: velocidade real (un./s)   */
    hal_float_t *joint_freq[RM_JOINTS];     /* OUT: freq enviada (passos/s)   */
    hal_bit_t   *joint_saturated[RM_JOINTS];/* OUT: 1 = freq batendo no teto  */

    /* --- I/O digital ------------------------------------------------------ */
    hal_bit_t   *out[RM_OUT_COUNT];         /* IN : saidas                    */
    hal_bit_t   *in[RM_IN_COUNT];           /* OUT: entradas                  */
    hal_bit_t   *in_not[RM_IN_COUNT];       /* OUT: entradas invertidas       */

    /* --- analogico -------------------------------------------------------- */
    hal_float_t *spindle_pwm;               /* IN : duty 0..1000 (PE6)        */
    hal_float_t *setpoint1;                 /* IN : reservado                 */
    hal_float_t *arc_voltage;               /* OUT: reservado (PC0, futuro)   */
    hal_float_t *pv1;                       /* OUT: reservado                 */

    /* --- parametros ------------------------------------------------------- */
    hal_float_t  scale[RM_JOINTS];          /* passos por unidade             */
    hal_float_t  pgain[RM_JOINTS];          /* ganho do laco de posicao (1/s) */
    hal_float_t  maxfreq[RM_JOINTS];        /* teto de frequencia (passos/s)  */
    hal_bit_t    out_invert[RM_OUT_COUNT];
    hal_bit_t    in_invert[RM_IN_COUNT];
} hal_data_t;

static hal_data_t *hd = NULL;
static int comp_id = -1;

/* ==========================================================================
 * ESTADO PRIVADO (fora da shm - nao e visivel na HAL)
 * ========================================================================== */
static int                sock_fd = -1;
static struct sockaddr_in board_addr;

/* Reconstrucao da posicao 64 bits por diferenca. O firmware manda
 * (passos << 22) num int32 que da wrap; a diferenca entre dois pacotes
 * consecutivos e sempre pequena, entao acumular diferencas e exato. */
static int64_t  fb_accum[RM_JOINTS];   /* posicao em contagens (passo << 22) */
static uint32_t fb_last[RM_JOINTS];    /* ultimo bruto recebido              */
static int      fb_primed = 0;         /* 0 = ainda nao sincronizou          */

static double   pos_cmd_prev[RM_JOINTS];
static double   pos_fb_prev[RM_JOINTS];
static int      cmd_primed = 0;

static uint32_t miss_count = 0;        /* ciclos consecutivos sem DATA       */

/* ==========================================================================
 * CHECAGEM DE VERSAO DO FIRMWARE
 * ========================================================================== */

/**
 * Consulta GET_INFO na porta de servico e confere o major do protocolo.
 *
 * Isto existe porque o pacote da v1 e da v2 tem o MESMO tamanho e os MESMOS
 * offsets - so o significado dos bits de I/O mudou. Sem esta checagem, um
 * firmware antigo aceitaria o pacote sem reclamar e acionaria o rele errado.
 * Falha silenciosa em saida de rele nao e aceitavel; por isso a recusa e
 * dura, com escape explicito via skip_version_check.
 *
 * Retorna 0 se compativel, -1 se incompativel ou sem resposta.
 * Roda em rtapi_app_main (fora do contexto realtime), entao pode bloquear.
 */
static int check_firmware_version(const char *board_ip)
{
    int                fd;
    struct sockaddr_in svc;
    struct timeval     tv;
    char               resp[128];
    ssize_t            n;
    int                serial = 0, proto = 1;   /* sem campo P = firmware v1 */
    char               ver[24] = "?", exp[40] = "?";

    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    /* 500 ms e folgado: a placa responde em microssegundos. O prazo grande
     * cobre ARP inicial e switch com spanning-tree preguicoso. */
    tv.tv_sec = 0; tv.tv_usec = 500000;
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    memset(&svc, 0, sizeof(svc));
    svc.sin_family = AF_INET;
    svc.sin_port   = htons(RM_SVC_PORT);
    if (inet_pton(AF_INET, board_ip, &svc.sin_addr) != 1) { close(fd); return -1; }

    /* Duas tentativas: a primeira costuma se perder resolvendo ARP */
    for (int attempt = 0; attempt < 2; attempt++) {
        if (sendto(fd, "GET_INFO", 8, 0,
                   (struct sockaddr *)&svc, sizeof(svc)) < 0) continue;

        n = recv(fd, resp, sizeof(resp) - 1, 0);
        if (n <= 0) continue;

        resp[n] = '\0';

        /* Formato: INFO:<serial>:<versao>:<experimento>[:P<protocolo>]
         * O campo P so existe a partir da v2. Sua ausencia identifica v1. */
        if (sscanf(resp, "INFO:%d:%23[^:]:%39[^:]:P%d",
                   &serial, ver, exp, &proto) >= 3) {
            rtapi_print_msg(RTAPI_MSG_INFO,
                "macrol_eth: placa serial=%d fw=%s (%s) protocolo=v%d\n",
                serial, ver, exp, proto);
            close(fd);

            if (hd) *(hd->serial) = (hal_u32_t)serial;

            if (proto != RM_PROTO_VERSION) {
                rtapi_print_msg(RTAPI_MSG_ERR,
                    "macrol_eth: INCOMPATIVEL - a placa fala o protocolo v%d e "
                    "este componente fala v%d.\n", proto, RM_PROTO_VERSION);
                rtapi_print_msg(RTAPI_MSG_ERR,
                    "macrol_eth: o pacote tem o mesmo tamanho nas duas versoes, "
                    "entao seguir adiante acionaria o pino ERRADO sem dar erro. "
                    "Atualize o firmware da placa.\n");
                return -1;
            }
            return 0;
        }

        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: resposta de GET_INFO nao reconhecida: '%s'\n", resp);
    }

    close(fd);
    rtapi_print_msg(RTAPI_MSG_ERR,
        "macrol_eth: a placa em %s nao respondeu GET_INFO na porta %d. "
        "Confira IP, cabo e se o firmware esta gravado.\n",
        board_ip, RM_SVC_PORT);
    return -1;
}

/* ==========================================================================
 * FUNCOES DE APOIO
 * ========================================================================== */

/**
 * Abre o socket UDP e o deixa em modo nao bloqueante com prazo controlado
 * manualmente. Retorna 0 em sucesso.
 *
 * Nao usamos connect(): a placa responde a partir do IP de origem do
 * datagrama, e manter o socket sem conexao deixa explicito na leitura de
 * quem veio cada resposta (util para diagnosticar duas placas na mesma rede).
 */
static int udp_open(const char *board_ip)
{
    struct sockaddr_in local;

    sock_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: nao consegui criar o socket: %s\n", strerror(errno));
        return -1;
    }

    /* Nao bloqueante: quem controla o prazo e o ppoll() do laco de recepcao.
     * O socket precisa ser nao bloqueante para que a drenagem apos o ppoll
     * nunca trave caso o pacote seja descartado entre as duas chamadas. */
    if (fcntl(sock_fd, F_SETFL, O_NONBLOCK) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: fcntl O_NONBLOCK falhou: %s\n", strerror(errno));
        close(sock_fd); sock_fd = -1;
        return -1;
    }

    /* Porta local efemera; a placa responde para a origem */
    memset(&local, 0, sizeof(local));
    local.sin_family      = AF_INET;
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    local.sin_port        = htons(0);
    if (bind(sock_fd, (struct sockaddr *)&local, sizeof(local)) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: bind falhou: %s\n", strerror(errno));
        close(sock_fd); sock_fd = -1;
        return -1;
    }

    memset(&board_addr, 0, sizeof(board_addr));
    board_addr.sin_family = AF_INET;
    board_addr.sin_port   = htons(RM_UDP_PORT);
    if (inet_pton(AF_INET, board_ip, &board_addr.sin_addr) != 1) {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: IP invalido '%s'\n", board_ip);
        close(sock_fd); sock_fd = -1;
        return -1;
    }

    return 0;
}

/**
 * Monta o bitmask das saidas a partir dos pinos HAL, aplicando o parametro
 * de inversao de cada uma. As posicoes de bit vem de out_tab, nunca do
 * indice do laco - por isso acrescentar saida de expansao no futuro nao
 * mexe em nada aqui.
 */
static uint32_t build_outputs(void)
{
    uint32_t bits = 0;
    int i;

    for (i = 0; i < RM_OUT_COUNT; i++) {
        int v = (*(hd->out[i])) ? 1 : 0;
        if (hd->out_invert[i]) v = !v;
        if (v) bits |= (1u << out_tab[i].bit);
    }
    return bits;
}

/**
 * Distribui o bitmask de entradas nos pinos HAL, gerando tambem a versao
 * negada de cada uma. Ter o par pronto evita que o usuario precise
 * instanciar componentes 'not' no .hal a mao - que e justamente o que a
 * GUI de configuracao quer eliminar.
 *
 * O firmware manda o NIVEL ELETRICO CRU. Todas as 10 entradas da SDETH sao
 * ativo baixo (pull-up + NPN fechando contra o GND), entao in_invert nasce
 * em 1 e o pino macrol.input.N ja sai com semantica logica: 1 = acionado.
 *
 * O bruto e publicado em macrol.input-raw. Serve para diagnostico: um pino
 * que fica preso em 0 no bruto com o sensor solto indica NPN em curto ou
 * pull-up aberto, coisa que a leitura logica esconde.
 */
static void spread_inputs(uint32_t bits)
{
    int i;

    *(hd->input_raw) = (hal_u32_t)bits;

    for (i = 0; i < RM_IN_COUNT; i++) {
        int v = (bits & (1u << in_tab[i].bit)) ? 1 : 0;
        if (hd->in_invert[i]) v = !v;
        *(hd->in[i])     = v;
        *(hd->in_not[i]) = !v;
    }
}

/**
 * Laco de posicao -> frequencia.
 *
 * O firmware nao aceita posicao: ele aceita frequencia em passos/s e integra
 * internamente em fatias de 1 ms. Entao o componente fecha a malha aqui:
 *
 *   freq = velocidade_comandada * escala        (feedforward, faz o grosso)
 *        + erro_de_posicao * escala * pgain     (corrige o acumulado)
 *
 * O feedforward sozinho ja acompanha a trajetoria; o termo proporcional so
 * limpa o residuo de arredondamento da fatia e o skew de rede. Por isso
 * pgain pode ser baixo - ganho alto aqui vira oscilacao audivel no motor.
 */
static double joint_freq_calc(int i, double dt)
{
    double scale   = hd->scale[i];
    double pos_cmd = *(hd->joint_pos_cmd[i]);
    double pos_fb  = *(hd->joint_pos_fb[i]);
    double vel_cmd, error, freq, maxf;

    if (scale == 0.0) return 0.0;         /* escala nao configurada: nao anda */

    vel_cmd = (pos_cmd - pos_cmd_prev[i]) / dt;   /* unidades/s               */
    error   = pos_cmd - pos_fb;                   /* unidades                 */

    freq = (vel_cmd * scale) + (error * scale * hd->pgain[i]);

    maxf = hd->maxfreq[i];
    if (maxf > RM_FW_MAX_FREQ) maxf = RM_FW_MAX_FREQ;   /* nunca acima do fw */

    if (freq >  maxf) { freq =  maxf; *(hd->joint_saturated[i]) = 1; }
    else if (freq < -maxf) { freq = -maxf; *(hd->joint_saturated[i]) = 1; }
    else *(hd->joint_saturated[i]) = 0;

    return freq;
}

/**
 * Integra o jointFeedback recebido na posicao absoluta de cada junta.
 * Trata o wrap do int32 fazendo a subtracao em aritmetica sem sinal
 * (subtracao com sinal em overflow e comportamento indefinido em C).
 */
static void update_feedback(const rm_fb_pkt_t *fb, double dt)
{
    int i;

    for (i = 0; i < RM_JOINTS; i++) {
        uint32_t raw = (uint32_t)fb->f.jointFeedback[i];
        int32_t  delta;
        double   pos;

        if (!fb_primed) {
            /* Primeiro pacote: adota o bruto como zero da contagem para que
             * pos-fb comece em 0 e o homing do LinuxCNC parta limpo. */
            fb_last[i]  = raw;
            fb_accum[i] = 0;
            continue;
        }

        delta = (int32_t)(raw - fb_last[i]);   /* wrap-safe */
        fb_last[i]   = raw;
        fb_accum[i] += delta;

        pos = (double)fb_accum[i] / (double)RM_FB_SCALE;   /* passos */
        if (hd->scale[i] != 0.0) pos /= hd->scale[i];      /* unidades */

        *(hd->joint_vel_fb[i]) = (pos - pos_fb_prev[i]) / dt;
        *(hd->joint_pos_fb[i]) = pos;
        pos_fb_prev[i] = pos;
    }

    if (!fb_primed) fb_primed = 1;
}

/**
 * Coloca todas as saidas do componente em estado seguro. Chamada quando o
 * link cai ou quando 'enable' esta em 0. NAO mexe em pos-fb: a posicao real
 * continua valendo, quem decide o que fazer com ela e o LinuxCNC.
 */
static void go_safe(void)
{
    int i;

    for (i = 0; i < RM_JOINTS; i++) {
        *(hd->joint_freq[i])      = 0.0;
        *(hd->joint_saturated[i]) = 0;
    }
    *(hd->status) = 0;
}

/* ==========================================================================
 * FUNCAO REALTIME - roda uma vez por ciclo do servo thread
 * ========================================================================== */
static void update(void *arg, long period)
{
    rm_cmd_pkt_t tx;
    rm_fb_pkt_t  rx;
    double       dt = (double)period * 1e-9;    /* periodo do servo em s */
    long long    t_start, deadline;
    int          got_data = 0, got_ack = 0;
    int          i;
    uint8_t      enable_mask = 0;

    (void)arg;

    if (sock_fd < 0) { go_safe(); return; }

    /* Na primeira passada alinha o comando anterior com o atual para nao
     * gerar um pico de velocidade a partir do nada. */
    if (!cmd_primed) {
        for (i = 0; i < RM_JOINTS; i++)
            pos_cmd_prev[i] = *(hd->joint_pos_cmd[i]);
        cmd_primed = 1;
    }

    /* ---------------- monta o WRITE ------------------------------------- */
    memset(&tx, 0, sizeof(tx));           /* zera o padding ate 64 bytes */
    tx.f.header = RM_HDR_WRITE;

    if (*(hd->enable)) {
        for (i = 0; i < RM_JOINTS; i++) {
            double f = 0.0;
            if (*(hd->joint_enable[i])) {
                f = joint_freq_calc(i, dt);
                enable_mask |= (1u << i);
            }
            tx.f.jointFreqCmd[i] = (int32_t)f;
            *(hd->joint_freq[i]) = f;
        }

        tx.f.setPoint[RM_SP_SPINDLE] = (float)(*(hd->spindle_pwm));
        tx.f.setPoint[1]             = (float)(*(hd->setpoint1));

        tx.f.jointEnable = enable_mask;
        tx.f.outputs     = build_outputs();
    } else {
        /* Desabilitado: manda o pacote assim mesmo (zerado) para segurar o
         * watchdog do firmware - se pararmos de transmitir, a placa entra em
         * failsafe e derruba fisicamente todas as saidas. */
        for (i = 0; i < RM_JOINTS; i++) *(hd->joint_freq[i]) = 0.0;
    }

    /* Guarda o comando desta volta para a derivada da proxima */
    for (i = 0; i < RM_JOINTS; i++)
        pos_cmd_prev[i] = *(hd->joint_pos_cmd[i]);

    /* ---------------- dispara WRITE e READ em sequencia ------------------ */
    t_start = rtapi_get_time();

    if (sendto(sock_fd, tx.raw, RM_BUFFER_SIZE, 0,
               (struct sockaddr *)&board_addr, sizeof(board_addr)) < 0) {
        miss_count++;
        go_safe();
        return;
    }

    {
        int32_t rd = RM_HDR_READ;
        if (sendto(sock_fd, &rd, sizeof(rd), 0,
                   (struct sockaddr *)&board_addr, sizeof(board_addr)) < 0) {
            miss_count++;
            go_safe();
            return;
        }
    }

    /* ---------------- coleta as respostas dentro do prazo ----------------
     * ppoll() dorme com resolucao de ns e acorda no instante em que o pacote
     * chega. Um laco de recv() em spin cumpriria o mesmo prazo, mas queimaria
     * a CPU inteira durante todo o timeout sempre que um pacote atrasasse ou
     * se perdesse - e 100% de um nucleo continuamente com a placa desligada. */
    deadline = t_start + (long long)timeout_us * 1000LL;

    while (!got_data || !got_ack) {
        struct pollfd  pfd;
        struct timespec ts;
        long long       remain = deadline - rtapi_get_time();
        ssize_t         n;

        if (remain <= 0) break;                     /* prazo esgotado */

        pfd.fd      = sock_fd;
        pfd.events  = POLLIN;
        pfd.revents = 0;
        ts.tv_sec   = (time_t)(remain / 1000000000LL);
        ts.tv_nsec  = (long)  (remain % 1000000000LL);

        if (ppoll(&pfd, 1, &ts, NULL) <= 0) break;  /* timeout, sinal ou erro */

        n = recv(sock_fd, rx.raw, RM_BUFFER_SIZE, 0);

        if (n < 0) continue;              /* EAGAIN: corrida rara, tenta de novo */
        if (n < (ssize_t)sizeof(int32_t)) { (*(hd->packet_error))++; continue; }

        switch (rx.f.header) {
        case RM_HDR_DATA:
            if (n < (ssize_t)RM_BUFFER_SIZE) { (*(hd->packet_error))++; break; }
            update_feedback(&rx, dt);
            spread_inputs(rx.f.inputs);
            *(hd->arc_voltage) = (double)rx.f.processVariable[RM_PV_ARC_VOLTAGE];
            *(hd->pv1)         = (double)rx.f.processVariable[1];
            *(hd->board_estop) = 0;
            got_data = 1;
            break;

        case RM_HDR_ACK:
            *(hd->board_estop) = 0;
            got_ack = 1;
            break;

        case RM_HDR_ESTOP:
            /* A placa reporta emergencia: aceita como resposta valida (o link
             * esta vivo) mas sinaliza para a cadeia de E-Stop do LinuxCNC. */
            *(hd->board_estop) = 1;
            if (n >= (ssize_t)RM_BUFFER_SIZE) {
                update_feedback(&rx, dt);
                spread_inputs(rx.f.inputs);
                got_data = 1;
            } else {
                got_ack = 1;
            }
            break;

        case RM_HDR_ERR:
            /* A placa rejeitou o payload: quase sempre divergencia de
             * dimensoes entre este arquivo e remora_protocol.h */
            (*(hd->packet_error))++;
            got_ack = 1;
            break;

        default:
            (*(hd->packet_error))++;
            break;
        }
    }

    *(hd->rtt_us) = (hal_u32_t)((rtapi_get_time() - t_start) / 1000);

    /* ---------------- avalia a saude do link ----------------------------- */
    if (got_data) {
        miss_count = 0;
    } else {
        miss_count++;
        (*(hd->no_response))++;
    }

    if (miss_count > (uint32_t)tolerance) {
        /* Perdemos a placa. Derruba o status para que a cadeia de E-Stop do
         * LinuxCNC abra. O firmware, do seu lado, ja tem watchdog proprio e
         * corta as saidas sozinho. */
        go_safe();
    } else {
        *(hd->status) = *(hd->board_estop) ? 0 : 1;
    }
}

/* ==========================================================================
 * EXPORTACAO DOS PINOS
 * ========================================================================== */

/**
 * Cria todos os pinos e parametros na HAL. Falhar aqui e fatal: sem os pinos
 * o componente nao tem interface nenhuma.
 */
static int export_pins(void)
{
    int r, i;

    /* --- controle geral --- */
    if ((r = hal_pin_bit_newf(HAL_IN,  &(hd->enable),       comp_id, "macrol.enable"))       < 0) return r;
    if ((r = hal_pin_bit_newf(HAL_OUT, &(hd->status),       comp_id, "macrol.status"))       < 0) return r;
    if ((r = hal_pin_bit_newf(HAL_OUT, &(hd->board_estop),  comp_id, "macrol.board-estop"))  < 0) return r;
    if ((r = hal_pin_u32_newf(HAL_OUT, &(hd->no_response),  comp_id, "macrol.no-response"))  < 0) return r;
    if ((r = hal_pin_u32_newf(HAL_OUT, &(hd->packet_error), comp_id, "macrol.packet-error")) < 0) return r;
    if ((r = hal_pin_u32_newf(HAL_OUT, &(hd->rtt_us),       comp_id, "macrol.rtt-us"))       < 0) return r;
    if ((r = hal_pin_u32_newf(HAL_OUT, &(hd->serial),       comp_id, "macrol.serial"))       < 0) return r;
    if ((r = hal_pin_u32_newf(HAL_OUT, &(hd->input_raw),    comp_id, "macrol.input-raw"))    < 0) return r;

    /* --- juntas --- */
    for (i = 0; i < RM_JOINTS; i++) {
        if ((r = hal_pin_bit_newf  (HAL_IN,  &(hd->joint_enable[i]),    comp_id, "macrol.joint.%d.enable", i))    < 0) return r;
        if ((r = hal_pin_float_newf(HAL_IN,  &(hd->joint_pos_cmd[i]),   comp_id, "macrol.joint.%d.pos-cmd", i))   < 0) return r;
        if ((r = hal_pin_float_newf(HAL_OUT, &(hd->joint_pos_fb[i]),    comp_id, "macrol.joint.%d.pos-fb", i))    < 0) return r;
        if ((r = hal_pin_float_newf(HAL_OUT, &(hd->joint_vel_fb[i]),    comp_id, "macrol.joint.%d.vel-fb", i))    < 0) return r;
        if ((r = hal_pin_float_newf(HAL_OUT, &(hd->joint_freq[i]),      comp_id, "macrol.joint.%d.freq", i))      < 0) return r;
        if ((r = hal_pin_bit_newf  (HAL_OUT, &(hd->joint_saturated[i]), comp_id, "macrol.joint.%d.saturated", i)) < 0) return r;

        if ((r = hal_param_float_newf(HAL_RW, &(hd->scale[i]),   comp_id, "macrol.joint.%d.scale", i))   < 0) return r;
        if ((r = hal_param_float_newf(HAL_RW, &(hd->pgain[i]),   comp_id, "macrol.joint.%d.pgain", i))   < 0) return r;
        if ((r = hal_param_float_newf(HAL_RW, &(hd->maxfreq[i]), comp_id, "macrol.joint.%d.maxfreq", i)) < 0) return r;

        /* Defaults conservadores: escala 0 significa "nao configurado" e o
         * eixo simplesmente nao anda ate o .ini definir STEP_SCALE. */
        hd->scale[i]   = 0.0;
        hd->pgain[i]   = 25.0;
        hd->maxfreq[i] = 100000.0;         /* margem sob o teto do firmware */
    }

    /* --- saidas digitais (nomeadas pela funcao na placa) --- */
    for (i = 0; i < RM_OUT_COUNT; i++) {
        if ((r = hal_pin_bit_newf  (HAL_IN, &(hd->out[i]),        comp_id, "%s", out_tab[i].name))        < 0) return r;
        if ((r = hal_param_bit_newf(HAL_RW, &(hd->out_invert[i]), comp_id, "%s.invert", out_tab[i].name)) < 0) return r;
        hd->out_invert[i] = 0;
    }

    /* --- entradas digitais --- */
    for (i = 0; i < RM_IN_COUNT; i++) {
        if ((r = hal_pin_bit_newf  (HAL_OUT, &(hd->in[i]),        comp_id, "%s", in_tab[i].name))        < 0) return r;
        if ((r = hal_pin_bit_newf  (HAL_OUT, &(hd->in_not[i]),    comp_id, "%s.not", in_tab[i].name))    < 0) return r;
        if ((r = hal_param_bit_newf(HAL_RW,  &(hd->in_invert[i]), comp_id, "%s.invert", in_tab[i].name)) < 0) return r;

        /* Default 1: TODAS as entradas da SDETH sao ativo baixo por
         * construcao (pull-up + NPN contra o GND). Com isso o pino HAL sai
         * com semantica logica - 1 = sensor acionado - e o instalador liga
         * direto em home-sw-in / probe-input sem inverter nada.
         * So mexa nisso se o sensor externo for de logica invertida. */
        hd->in_invert[i] = 1;
    }

    /* --- analogico --- */
    if ((r = hal_pin_float_newf(HAL_IN,  &(hd->spindle_pwm), comp_id, "macrol.spindle-pwm")) < 0) return r;
    if ((r = hal_pin_float_newf(HAL_IN,  &(hd->setpoint1),   comp_id, "macrol.setpoint.1"))  < 0) return r;
    if ((r = hal_pin_float_newf(HAL_OUT, &(hd->arc_voltage), comp_id, "macrol.arc-voltage")) < 0) return r;
    if ((r = hal_pin_float_newf(HAL_OUT, &(hd->pv1),         comp_id, "macrol.pv.1"))        < 0) return r;

    return 0;
}

/* ==========================================================================
 * CICLO DE VIDA DO COMPONENTE
 * ========================================================================== */
int rtapi_app_main(void)
{
    int r, i;

    comp_id = hal_init("macrol_eth");
    if (comp_id < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "macrol_eth: hal_init falhou\n");
        return comp_id;
    }

    hd = hal_malloc(sizeof(hal_data_t));
    if (hd == NULL) {
        rtapi_print_msg(RTAPI_MSG_ERR, "macrol_eth: hal_malloc falhou\n");
        hal_exit(comp_id);
        return -1;
    }
    memset(hd, 0, sizeof(hal_data_t));

    if ((r = export_pins()) < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "macrol_eth: falha ao exportar pinos\n");
        hal_exit(comp_id);
        return r;
    }

    /* Confere a versao ANTES de abrir o canal realtime. Um firmware de outra
     * versao aceita o pacote sem reclamar e aciona o pino errado. */
    if (!skip_version_check) {
        if (check_firmware_version(ip) < 0) {
            rtapi_print_msg(RTAPI_MSG_ERR,
                "macrol_eth: abortando. Se souber o que esta fazendo, "
                "recarregue com skip_version_check=1.\n");
            hal_exit(comp_id);
            return -1;
        }
    } else {
        rtapi_print_msg(RTAPI_MSG_ERR,
            "macrol_eth: AVISO - checagem de versao do firmware desativada.\n");
    }

    if (udp_open(ip) < 0) {
        hal_exit(comp_id);
        return -1;
    }

    /* Zera o estado privado */
    for (i = 0; i < RM_JOINTS; i++) {
        fb_accum[i]     = 0;
        fb_last[i]      = 0;
        pos_cmd_prev[i] = 0.0;
        pos_fb_prev[i]  = 0.0;
    }
    fb_primed  = 0;
    cmd_primed = 0;
    miss_count = 0;

    /* uses_fp = 1 (aritmetica de ponto flutuante), reentrant = 0 */
    r = hal_export_funct("macrol.update", update, NULL, 1, 0, comp_id);
    if (r < 0) {
        rtapi_print_msg(RTAPI_MSG_ERR, "macrol_eth: hal_export_funct falhou\n");
        close(sock_fd); sock_fd = -1;
        hal_exit(comp_id);
        return r;
    }

    rtapi_print_msg(RTAPI_MSG_INFO,
        "macrol_eth: pronto. placa=%s:%d prazo=%dus tolerancia=%d ciclos "
        "(%d saidas, %d entradas)\n",
        ip, RM_UDP_PORT, timeout_us, tolerance, RM_OUT_COUNT, RM_IN_COUNT);

    hal_ready(comp_id);
    return 0;
}

void rtapi_app_exit(void)
{
    if (sock_fd >= 0) { close(sock_fd); sock_fd = -1; }
    if (comp_id >= 0) hal_exit(comp_id);
}

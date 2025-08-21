// uart_sim.c — Simulare UART cu FSM-uri TX/RX, configurabile din tastatura,
// cu print pe fiecare stare pentru a exemplifica protocolul.
//
// Build: gcc -O2 -std=c11 uart_sim.c -o uart_sim
// Run:   ./uart_sim
//
// Notă: simulatorul rulează discret pe "tick-uri" la frecvența (baud * oversample).
// La fiecare tick se avansează atât TX cât și RX. Tracing-ul este detaliat,
// deci output-ul poate fi voluminos pentru mesaje lungi / oversampling mare.

#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>

/* ================== Config & tipuri ================== */

typedef enum { PAR_NONE=0, PAR_EVEN=1, PAR_ODD=2 } parity_t;

typedef struct {
    unsigned baud;        // bps (ex: 9600)
    unsigned data_bits;   // 5..8
    parity_t parity;      // NONE / EVEN / ODD
    unsigned stop_bits;   // 1 sau 2
    unsigned oversample;  // 8 sau 16 tipic
} UartCfg;

#define RX_BUF_SZ 4096
#define TX_BUF_SZ 4096

/* ================== Ring buffer simplu ================== */
typedef struct {
    uint8_t buf[RX_BUF_SZ];
    unsigned head, tail;
} RingRx;

typedef struct {
    uint8_t buf[TX_BUF_SZ];
    unsigned head, tail;
} RingTx;

static int rx_push(RingRx* r, uint8_t b) {
    unsigned n = (r->head + 1u) % RX_BUF_SZ;
    if (n == r->tail) return 0; // plin
    r->buf[r->head] = b; r->head = n; return 1;
}
static int rx_pop(RingRx* r, uint8_t* b) {
    if (r->tail == r->head) return 0;
    *b = r->buf[r->tail]; r->tail = (r->tail + 1u) % RX_BUF_SZ; return 1;
}
static int tx_push(RingTx* t, uint8_t b) {
    unsigned n = (t->head + 1u) % TX_BUF_SZ;
    if (n == t->tail) return 0;
    t->buf[t->head] = b; t->head = n; return 1;
}
static int tx_pop(RingTx* t, uint8_t* b) {
    if (t->tail == t->head) return 0;
    *b = t->buf[t->tail]; t->tail = (t->tail + 1u) % TX_BUF_SZ; return 1;
}
static int tx_empty(const RingTx* t) { return t->tail == t->head; }
static unsigned tx_count(const RingTx* t) {
    if (t->head >= t->tail) return t->head - t->tail;
    return TX_BUF_SZ - t->tail + t->head;
}

/* ================== UART FSM ================== */

typedef enum { TX_IDLE=0, TX_START, TX_DATA, TX_PARITY, TX_STOP } TxState;
typedef enum { RX_IDLE=0, RX_START_DET, RX_START_HALF, RX_DATA, RX_PARITY, RX_STOP } RxState;

typedef struct Uart {
    const char* name;      // "A" sau "B" pentru printuri
    UartCfg cfg;

    // pin logic (nivel pe linia TX generat aici; RX citit din "fir")
    int tx_pin;      // 1 = idle
    int* rx_wire;    // pointer la "fir" extern (nivel 0/1) - conectat din afara

    // TX
    TxState tx_state;
    unsigned tx_subtick;     // 0..oversample-1
    unsigned tx_bit_idx;     // 0..data_bits-1
    uint8_t  tx_shift;
    uint8_t  tx_parity_bit;  // XOR(data) pentru EVEN; pentru ODD inversăm
    unsigned tx_stop_left;   // 1 sau 2
    RingTx   txq;

    // RX
    RxState  rx_state;
    unsigned rx_subtick;
    unsigned rx_bit_idx;
    uint8_t  rx_shift;
    uint8_t  rx_parity_acc;
    int      rx_frame_err;
    int      rx_parity_err;
    RingRx   rxq;

    // Timp global pentru print (număr de tick-uri executate)
    unsigned long long ticks;
    int verbose; // 1 = trace pe stari
} Uart;

/* XOR de paritate pe 8 biti */
static inline uint8_t parity8(uint8_t v) {
    v ^= v >> 4; v &= 0x0F;
    static const uint8_t lut[16] = {0,1,1,0,1,0,0,1,1,0,0,1,0,1,1,0};
    return lut[v];
}

/* Helpers de print */
static const char* tx_state_name(TxState s) {
    switch(s){
        case TX_IDLE:  return "TX_IDLE";
        case TX_START: return "TX_START";
        case TX_DATA:  return "TX_DATA";
        case TX_PARITY:return "TX_PARITY";
        case TX_STOP:  return "TX_STOP";
        default: return "?";
    }
}
static const char* rx_state_name(RxState s) {
    switch(s){
        case RX_IDLE:        return "RX_IDLE";
        case RX_START_DET:   return "RX_START_DET";
        case RX_START_HALF:  return "RX_START_HALF";
        case RX_DATA:        return "RX_DATA";
        case RX_PARITY:      return "RX_PARITY";
        case RX_STOP:        return "RX_STOP";
        default: return "?";
    }
}
static const char* parity_name(parity_t p) {
    switch(p){
        case PAR_NONE: return "NONE";
        case PAR_EVEN: return "EVEN";
        case PAR_ODD:  return "ODD";
        default: return "?";
    }
}

/* Initializeaza UART */
static void uart_init(Uart* u, const char* name, UartCfg cfg, int* rx_wire_ptr, int verbose) {
    memset(u, 0, sizeof(*u));
    u->name = name;
    u->cfg = cfg;
    u->rx_wire = rx_wire_ptr;
    u->tx_pin = 1; // idle
    u->tx_state = TX_IDLE;
    u->rx_state = RX_IDLE;
    u->verbose = verbose;
}

/* API Non-blocant */
static int uart_write_byte(Uart* u, uint8_t b) {
    return tx_push(&u->txq, b);
}
static int uart_read_byte(Uart* u, uint8_t* b) {
    return rx_pop(&u->rxq, b);
}

/* Trace intrare stare TX */
static void trace_tx(Uart* u, const char* what) {
    if (!u->verbose) return;
    printf("[t=%llu] %s %-10s %s (TXpin=%d)\n",
           u->ticks, u->name, tx_state_name(u->tx_state), what, u->tx_pin);
}
/* Trace intrare stare RX */
static void trace_rx(Uart* u, const char* what) {
    if (!u->verbose) return;
    printf("[t=%llu] %s %-12s %s (RXwire=%d)\n",
           u->ticks, u->name, rx_state_name(u->rx_state), what, *u->rx_wire);
}

/* Un "tic" de ceas la frecventa = baud * oversample */
static void uart_tick(Uart* u) {
    const unsigned OS = u->cfg.oversample;
    u->ticks++;

    /* --------- TX --------- */
    if (++u->tx_subtick >= OS) {
        u->tx_subtick = 0;

        switch (u->tx_state) {
        case TX_IDLE: {
            if (!tx_empty(&u->txq)) {
                tx_pop(&u->txq, &u->tx_shift);
                u->tx_bit_idx = 0;
                // calculeaza paritatea pe byte; ulterior vom masca la data_bits
                uint8_t data_mask = (u->cfg.data_bits >= 8) ? 0xFFu : (uint8_t)((1u << u->cfg.data_bits) - 1u);
                uint8_t data_bits_val = u->tx_shift & data_mask;
                u->tx_parity_bit = parity8(data_bits_val) & 1u; // pentru EVEN
                if (u->cfg.parity == PAR_ODD) u->tx_parity_bit ^= 1u; // ODD = invers
                // START
                u->tx_pin = 0;
                u->tx_state = TX_START;
                u->tx_stop_left = (u->cfg.stop_bits >= 1) ? u->cfg.stop_bits : 1;
                trace_tx(u, "LOAD byte -> START (0)");
            } else {
                u->tx_pin = 1; // idle
                // nu spamam trace in IDLE gol
            }
            break;
        }
        case TX_START:
            // dupa 1 bit-time → primul bit de data (LSB first)
            u->tx_pin = (u->tx_shift & 0x01) ? 1 : 0;
            u->tx_state = TX_DATA;
            u->tx_bit_idx = 1;
            {
                char msg[64];
                snprintf(msg, sizeof(msg), "DATA[0]=%d", (u->tx_shift & 1));
                trace_tx(u, msg);
            }
            break;

        case TX_DATA:
            if (u->tx_bit_idx < u->cfg.data_bits) {
                int bit = (u->tx_shift >> u->tx_bit_idx) & 1;
                u->tx_pin = bit ? 1 : 0;
                {
                    char msg[64];
                    snprintf(msg, sizeof(msg), "DATA[%u]=%d", u->tx_bit_idx, bit);
                    trace_tx(u, msg);
                }
                u->tx_bit_idx++;
            } else {
                if (u->cfg.parity != PAR_NONE) {
                    // trimite bitul de paritate
                    u->tx_pin = u->tx_parity_bit ? 1 : 0;
                    u->tx_state = TX_PARITY;
                    {
                        char msg[64];
                        snprintf(msg, sizeof(msg), "PARITY=%d (%s)", u->tx_parity_bit, parity_name(u->cfg.parity));
                        trace_tx(u, msg);
                    }
                } else {
                    // direct STOP
                    u->tx_pin = 1;
                    u->tx_state = TX_STOP;
                    {
                        char msg[64];
                        snprintf(msg, sizeof(msg), "STOP (1) x%u", u->tx_stop_left);
                        trace_tx(u, msg);
                    }
                }
            }
            break;

        case TX_PARITY:
            // dupa paritate -> STOP
            u->tx_pin = 1;
            u->tx_state = TX_STOP;
            {
                char msg[64];
                snprintf(msg, sizeof(msg), "STOP (1) x%u", u->tx_stop_left);
                trace_tx(u, msg);
            }
            break;

        case TX_STOP:
            if (u->tx_stop_left > 1) {
                u->tx_stop_left--;
                u->tx_pin = 1;
                trace_tx(u, "STOP continue (1)");
            } else {
                u->tx_state = TX_IDLE;
                trace_tx(u, "IDLE");
            }
            break;
        }
    }

    /* --------- RX --------- */
    switch (u->rx_state) {
    case RX_IDLE:
        // detecteaza tranzitie spre 0 (start)
        if (*u->rx_wire == 0) {
            u->rx_state = RX_START_DET;
            u->rx_subtick = 0;
            trace_rx(u, "detect START (falling)");
        }
        break;

    case RX_START_DET:
        // asteapta jumatate de bit pentru a proba centrul
        if (++u->rx_subtick >= (OS/2)) {
            u->rx_subtick = 0;
            u->rx_state = RX_START_HALF;
            trace_rx(u, "probe mid-start");
        }
        break;

    case RX_START_HALF:
        if (*u->rx_wire == 0) {
            u->rx_state = RX_DATA;
            u->rx_bit_idx = 0;
            u->rx_shift = 0;
            u->rx_parity_acc = 0;
            u->rx_frame_err = 0;
            u->rx_parity_err = 0;
            u->rx_subtick = 0;
            trace_rx(u, "START confirmed");
        } else {
            // fals start
            u->rx_state = RX_IDLE;
            trace_rx(u, "false START -> IDLE");
        }
        break;

    case RX_DATA:
        if (++u->rx_subtick >= OS) {
            u->rx_subtick = 0;
            int bit = *u->rx_wire ? 1 : 0;
            if (u->rx_bit_idx < 8) {
                // compunem pe 8 biti, vom ignora cei peste data_bits
                u->rx_shift |= (bit << u->rx_bit_idx);
            }
            u->rx_parity_acc ^= bit;
            {
                char msg[64];
                snprintf(msg, sizeof(msg), "sample DATA[%u]=%d", u->rx_bit_idx, bit);
                trace_rx(u, msg);
            }
            u->rx_bit_idx++;

            if (u->rx_bit_idx >= u->cfg.data_bits) {
                u->rx_state = (u->cfg.parity != PAR_NONE) ? RX_PARITY : RX_STOP;
            }
        }
        break;

    case RX_PARITY:
        if (++u->rx_subtick >= OS) {
            u->rx_subtick = 0;
            int pbit = *u->rx_wire ? 1 : 0;
            int expected = (u->rx_parity_acc & 1);
            if (u->cfg.parity == PAR_ODD) expected ^= 1;
            u->rx_parity_err = (pbit != expected);
            {
                char msg[80];
                snprintf(msg, sizeof(msg), "sample PARITY=%d expected=%d [%s]",
                         pbit, expected, u->rx_parity_err ? "ERROR" : "OK");
                trace_rx(u, msg);
            }
            u->rx_state = RX_STOP;
        }
        break;

    case RX_STOP:
        if (++u->rx_subtick >= OS) {
            u->rx_subtick = 0;
            int stop = *u->rx_wire ? 1 : 0;
            u->rx_frame_err = (!stop);
            {
                char msg[64];
                snprintf(msg, sizeof(msg), "sample STOP=%d [%s]", stop, u->rx_frame_err ? "FRAMING_ERR" : "OK");
                trace_rx(u, msg);
            }

            // „Livreaza” octetul (bitii peste data_bits sunt 0)
            rx_push(&u->rxq, u->rx_shift);

            if (u->verbose) {
                printf("[t=%llu] %s RECV byte=0x%02X '%c'%s%s\n",
                       u->ticks, u->name, u->rx_shift,
                       (u->rx_shift>=32 && u->rx_shift<127)?(char)u->rx_shift:'.',
                       u->rx_frame_err ? " FRAMING_ERR":"", u->rx_parity_err ? " PARITY_ERR":"" );
            }

            u->rx_state = RX_IDLE;
        }
        break;
    }
}

/* ================== "Linii" de interconectare ================== */

typedef struct {
    int line_A_to_B; // nivel pentru RX al lui B (vin din TX al lui A)
    int line_B_to_A; // nivel pentru RX al lui A (vin din TX al lui B)
} Link;

static void link_init(Link* L) {
    L->line_A_to_B = 1; // idle
    L->line_B_to_A = 1; // idle
}

static void link_update_from_tx(Link* L, const struct Uart* A, const struct Uart* B) {
    L->line_A_to_B = A->tx_pin ? 1 : 0;
    L->line_B_to_A = B->tx_pin ? 1 : 0;
}

/* ruleaza simularea pana se golesc cozile si ambele UART-uri sunt idle,
   sau pana la un numar maxim de tick-uri (de siguranta) */
static void simulate(Uart* A, Uart* B, Link* L, unsigned long long max_ticks) {
    for (unsigned long long t = 0; t < max_ticks; ++t) {
        link_update_from_tx(L, A, B);  // firul ia nivelul TX curent
        uart_tick(A);
        uart_tick(B);

        int done =
            tx_empty(&A->txq) && tx_empty(&B->txq) &&
            A->tx_state == TX_IDLE && B->tx_state == TX_IDLE &&
            A->rx_state == RX_IDLE && B->rx_state == RX_IDLE;

        if (done) break;
    }
}

/* ================== Input utils ================== */

static unsigned read_uint(const char* prompt, unsigned defv) {
    char buf[128];
    printf("%s [%u]: ", prompt, defv);
    if (!fgets(buf, sizeof(buf), stdin)) return defv;
    char* p = buf; while (isspace((unsigned char)*p)) ++p;
    if (*p == '\0') return defv;
    unsigned v = (unsigned)strtoul(p, NULL, 10);
    return v ? v : defv;
}

static parity_t read_parity(const char* prompt, parity_t defp) {
    char buf[128];
    printf("%s (none/even/odd) [%s]: ",
           prompt,
           (defp==PAR_NONE?"none":defp==PAR_EVEN?"even":"odd"));
    if (!fgets(buf, sizeof(buf), stdin)) return defp;
    for (char* p=buf; *p; ++p) *p=(char)tolower((unsigned char)*p);
    if (strstr(buf,"even")) return PAR_EVEN;
    if (strstr(buf,"odd"))  return PAR_ODD;
    if (strstr(buf,"none") || buf[0]=='\n' || buf[0]=='\0') return PAR_NONE;
    return defp;
}

static int read_yesno(const char* prompt, int defy) {
    char buf[32];
    printf("%s [%s]: ", prompt, defy?"y":"n");
    if (!fgets(buf, sizeof(buf), stdin)) return defy;
    if (buf[0]=='\n' || buf[0]=='\0') return defy;
    return (buf[0]=='y' || buf[0]=='Y') ? 1 : 0;
}

static void read_line(const char* prompt, char* out, size_t outsz) {
    printf("%s: ", prompt);
    if (!fgets(out, (int)outsz, stdin)) { out[0]='\0'; return; }
    size_t n = strlen(out);
    if (n && out[n-1]=='\n') out[n-1]='\0';
}

/* ================== MAIN ================== */

int main(void) {
    UartCfg cfgA = {9600, 8, PAR_NONE, 1, 16};
    UartCfg cfgB = cfgA;

    printf("=== UART Simulator (A <-> B) ===\n");

    // Config A
    printf("\nConfig UART A\n");
    cfgA.baud       = read_uint("Baud", cfgA.baud);
    cfgA.data_bits  = read_uint("Data bits (5..8)", cfgA.data_bits);
    if (cfgA.data_bits < 5) cfgA.data_bits = 5; if (cfgA.data_bits>8) cfgA.data_bits = 8;
    cfgA.parity     = read_parity("Parity", cfgA.parity);
    cfgA.stop_bits  = read_uint("Stop bits (1/2)", cfgA.stop_bits);
    if (cfgA.stop_bits<1) cfgA.stop_bits=1; if (cfgA.stop_bits>2) cfgA.stop_bits=2;
    cfgA.oversample = read_uint("Oversample (8/16)", cfgA.oversample);
    if (cfgA.oversample<2) cfgA.oversample=8;

    // Config B (poți păstra aceleași sau diferite)
    printf("\nConfig UART B\n");
    cfgB.baud       = read_uint("Baud", cfgB.baud);
    cfgB.data_bits  = read_uint("Data bits (5..8)", cfgB.data_bits);
    if (cfgB.data_bits < 5) cfgB.data_bits = 5; if (cfgB.data_bits>8) cfgB.data_bits = 8;
    cfgB.parity     = read_parity("Parity", cfgB.parity);
    cfgB.stop_bits  = read_uint("Stop bits (1/2)", cfgB.stop_bits);
    if (cfgB.stop_bits<1) cfgB.stop_bits=1; if (cfgB.stop_bits>2) cfgB.stop_bits=2;
    cfgB.oversample = read_uint("Oversample (8/16)", cfgB.oversample);
    if (cfgB.oversample<2) cfgB.oversample=8;

    int verboseA = read_yesno("\nVerbose trace pentru UART A? (y/n)", 1);
    int verboseB = read_yesno("Verbose trace pentru UART B? (y/n)", 1);

    char msgA[2048], msgB[2048];
    read_line("\nMesaj trimis de A -> B", msgA, sizeof(msgA));
    read_line("Mesaj trimis de B -> A (optional, poate fi gol)", msgB, sizeof(msgB));

    // Pregătim link-ul și UART-urile
    Link link;
    link_init(&link);

    Uart A, B;
    uart_init(&A, "A", cfgA, &link.line_B_to_A, verboseA);
    uart_init(&B, "B", cfgB, &link.line_A_to_B, verboseB);

    // Push mesaje in cozi
    for (size_t i=0; i<strlen(msgA); ++i) {
        if (!uart_write_byte(&A, (uint8_t)msgA[i])) {
            fprintf(stderr, "A: TX buffer plin, caracter pierdut: %c\n", msgA[i]);
        }
    }
    for (size_t i=0; i<strlen(msgB); ++i) {
        if (!uart_write_byte(&B, (uint8_t)msgB[i])) {
            fprintf(stderr, "B: TX buffer plin, caracter pierdut: %c\n", msgB[i]);
        }
    }

    // estimare tichete necesare: pentru cel mai lung mesaj si cei mai multi biti
    unsigned max_data_bits = (cfgA.data_bits > cfgB.data_bits) ? cfgA.data_bits : cfgB.data_bits;
    unsigned has_parA = (cfgA.parity != PAR_NONE) ? 1u : 0u;
    unsigned has_parB = (cfgB.parity != PAR_NONE) ? 1u : 0u;
    unsigned frame_bits_A = 1u + cfgA.stop_bits + cfgA.data_bits + has_parA;
    unsigned frame_bits_B = 1u + cfgB.stop_bits + cfgB.data_bits + has_parB;
    unsigned frame_bits = (frame_bits_A > frame_bits_B) ? frame_bits_A : frame_bits_B;
    unsigned os = (cfgA.oversample > cfgB.oversample) ? cfgA.oversample : cfgB.oversample;
    size_t max_len = (strlen(msgA) > strlen(msgB)) ? strlen(msgA) : strlen(msgB);

    unsigned long long ticks_budget =
        (unsigned long long)max_len * frame_bits * os + 1000ULL;

    printf("\n--- Pornesc simularea ---\n");
    printf("A: %u %u%s%u, OS=%u | B: %u %u%s%u, OS=%u\n",
           cfgA.baud, cfgA.data_bits, (cfgA.parity==PAR_NONE?"N":(cfgA.parity==PAR_EVEN?"E":"O")),
           cfgA.stop_bits, cfgA.oversample,
           cfgB.baud, cfgB.data_bits, (cfgB.parity==PAR_NONE?"N":(cfgB.parity==PAR_EVEN?"E":"O")),
           cfgB.stop_bits, cfgB.oversample);

    simulate(&A, &B, &link, ticks_budget);

    // Afisam ce a primit fiecare
    printf("\n--- Rezultate ---\n");
    printf("B a primit: ");
    uint8_t ch;
    while (uart_read_byte(&B, &ch)) putchar((char)ch);
    putchar('\n');

    printf("A a primit: ");
    while (uart_read_byte(&A, &ch)) putchar((char)ch);
    putchar('\n');

    printf("\nGata.\n");
    return 0;
}

# Sintesi dei materiali didattici

Appunti personali ricavati dai PDF in `materiale/`. Non sostituiscono il materiale originale, che resta di proprietà dei rispettivi autori.

## 1. Sistema a produzioni — Prof. Rosario Sorbello (45 pagine)

**Tema:** agenti intelligenti e sistemi a produzioni per il controllo di un robot in un mondo a griglia.

- Un agente è composto da **architettura + programma**: l'architettura riceve le percezioni dai sensori ed esegue le azioni sugli attuatori; il programma è la funzione che trasforma le percezioni in azioni.
- L'esempio è un agente **stimolo-risposta** (come la macchina di Grey Walter, 1953): reagisce in tempo reale senza uno stato interno.
- Il mondo è bidimensionale. Otto sensori binari `s1..s8` indicano se le celle vicine sono libere (`0`) od occupate (`1`).
- Le 256 combinazioni dei sensori vengono ridotte a 4 caratteristiche: `X1 = s2 + s3` (NORD), `X2 = s4 + s5` (EST), `X3 = s6 + s7` (SUD), `X4 = s1 + s8` (OVEST). La somma è un OR logico.
- Un **sistema a produzioni** è una lista ordinata di regole `condizione → azione`: la condizione è una funzione booleana delle caratteristiche, l'azione può essere primitiva, una chiamata a un altro sistema o un insieme di azioni simultanee. Si esegue solo la **prima regola vera**; se nessuna è vera si applica il default (NORD).
- Regole base: `X4·X1 → NORD`, `X3·X4 → OVEST`, `X2·X3 → SUD`, `X1·X2 → EST`, `1 → NORD`. Il robot percorre il perimetro di muri e isole, ma non ha una mappa globale né un obiettivo.
- **Versione 2:** aggiunge una memoria minima (direzione + flag `recupero`). Le vecchie regole diventano R6–R10; nuove regole R1–R5 gestiscono spazi stretti e fondi ciechi: destra libera → gira e avanza, altrimenti avanti, altrimenti sinistra, altrimenti dietro (inversione di marcia), altrimenti STOP.
- Il recupero si attiva quando ci sono due pareti opposte o quando la mossa originale è bloccata, e resta attivo fino a reset, cambio scenario o modifica della mappa.
- Codice: `robot_stimolo_risposta.py` (Tkinter) e notebook Colab (ipywidgets). Le parti da modificare sono `decidi()`, `Mondo.passo()` e l'interfaccia (`disegna()`, `esegui()`, `azzera()`).
- Prove richieste: stanza vuota e isola centrale (comportamento invariato), fondo cieco (inversione), quattro lati occupati (STOP), rilevamento cicli con posizione + direzione + modalità.

## 2. Pioneer 3-DX: comportamenti in sequenza — Prof. Rosario Sorbello (27 pagine)

**Tema:** controller Webots che esegue 13 comportamenti uno dopo l'altro.

- Il programma si organizza in: inizializzazione, funzioni di controllo, lista dei comportamenti, blocco principale.
- `Robot()` crea l'interfaccia con Webots; `getBasicTimeStep()` restituisce il passo in millisecondi (es. 32 ms). Vengono recuperati i dispositivi: `left wheel`, `right wheel`, `lift motor`, `finger motor::left`.
- Le ruote vengono configurate con `setPosition(float("inf"))` per la rotazione continua e `setVelocity(0.0)`.
- `step(seconds)` esegue `robot.step(time_step)` in un ciclo finché non è trascorso il tempo richiesto; la durata'effettiva arrotonda per eccesso al multiplo del passo. Se `robot.step()` restituisce `-1`, il programma termina con `SystemExit`.
- Funzioni di moto: `lift(position)` e `moveFingers(position)` (metri, giunti della pinza), `moveForwards(speed)` (entrambe le ruote alla stessa velocità, rad/s), `turn(speed)` (ruote in versi opposti), `stop(seconds)`.
- `esegui_per(azione, valore, durata)` chiama la funzione, attende e poi azzera le ruote con `stop(0.0)`.
- I comportamenti sono `lambda` memorizzate in una lista: costruire la lista non muove il robot; `comportamenti[i]()` esegue la funzione, mentre `comportamenti[i]` la recupera soltanto.
- Sequenza: preparazione e presa (comportamenti 0–5), rotazione, avanzamento, rilascio (6–12). Durata nominale totale 15,5 s.
- Il blocco principale usa `for i in range(len(comportamenti))`; al termine un `while robot.step(time_step) != -1: pass` mantiene attiva la simulazione senza ripetere la sequenza.
- Differenza rispetto al C originale: qui i primi comandi sono separati in comportamenti autonomi con attese proprie; `stop(0.0)` non introduce passi di simulazione.
- Limiti: i comandi sono a tempo e non ci sono sensori di posizione, contatto od ostacoli; il controller non verifica che la presa sia avvenuta.

## 3. Python: tipi built-in e sequenze — Prof. Orazio Gambino (47 pagine)

**Tema:** strutture dati built-in di Python: tuple, liste, set, dizionari.

- **Tuple:** sequenze immutabili di oggetti anche eterogenei, definite con la virgola e solitamente tra parentesi rotonde. `t=(12,)` è una tupla di un elemento, `t=()` quella vuota.
- Operazioni comuni alle sequenze: `len()`, indicizzazione con `[]` (anche indici negativi), slicing, operatore `in`, concatenazione `+`, ripetizione `*`, `min()`, `max()`, `index()`, `count()`.
- **Liste:** sequenze mutabili tra parentesi quadre. Oltre alle operazioni delle tuple, supportano `l[0] = valore`, `del l[0]`, `append()`, `extend()`, `insert()`, `pop()`, `remove()`, `sort()`, `reverse()`, `copy()`, `clear()`.
- Iterazione: meglio `for elemento in lista` invece di `for i in range(len(lista))`. Liste di tuple per rappresentare tabelle; liste di liste per matrici 2D.
- `append()` aggiunge un elemento (anche una sottolista), mentre `+` concatena gli elementi sullo stesso livello: sono operazioni diverse.
- **Aliasing:** `b = a` non copia la lista, condivide lo stesso indirizzo di memoria (`id()`); modificar `b` modifica anche `a`. Per una vera copia servono `.copy()` o una comprensione annidata.
- Comprensioni di liste: `[i for i in range(10)]`, `[i**2 for i in range(10)]`, `[0]*9`, slicing con passo (`powers[::2]`, `powers[-1::-1]`).
- **Set e frozenset:** insiemi non ordinati di elementi unici; il set è mutabile, il frozenset immutabile. `set()` crea l'insieme vuoto. Metodi: `add()`, `remove()`, `discard()`, `pop()`, `copy()`, `clear()`, più le operazioni insiemistiche.
- **Dizionari:** coppie chiave→valore, mutabili e non ordinati. Le chiavi devono essere hashabili (stringhe, interi, tuple, frozenset; non liste). Accesso con `d[chiave]`, verifica con `in`, rimozione con `del`.
- Metodi principali: `keys()`, `values()`, `items()`, `get()`, `pop()`, `popitem()`, `update()`, `copy()`, `clear()`.
- Esempi: rubrica come lista di dizionari e calcolo del valore di una mano di briscola.

## 4. Introduzione a Python per la robotica — Prof. Rosario Sorbello (57 pagine)

**Tema:** fondamenti del linguaggio e obiettivi didattici del corso.

- Obiettivi: rappresentare un automa a stati finiti (FSA) con un dizionario o una lista di liste, implementare un controller Webots usando funzioni e un po' di classi, gestire un FSA dinamico costruito da una stringa di messaggi.
- **Variabili e tipi:** identificatori validi (lettere, cifre, underscore; non parole riservate; case-sensitive). Tipi numerici `int`, `float`, `complex`; `type()` restituisce la classe del valore. Python inferisce il tipo dal valore assegnato.
- **Procedurale vs oggetti:** nelle funzioni i dati e le operazioni sono entità distinte; negli oggetti coesistono variabili (attributi) e funzioni (metodi), con sintassi `oggetto.metodo(...)`.
- **Conversioni:** implicite (es. `int * float → float`, `/` restituisce sempre `float`) ed esplicite con `int()`, `float()`, `complex()`, `str()`. `input()` restituisce sempre una stringa, quindi va convertita.
- **Operatori:** aritmetici (`+ - * / // % **`), booleani (`and`, `or`, `not`), di confronto (`== != < <= > >=`), bitwise (`<< >> & | ^ ~`). Attenzione alla differenza tra `=` (assegnazione) e `==` (confronto).
- **Caratteri e stringhe:** `ord()` e `chr()` convertono tra caratteri e codici ASCII. Le stringhe si indicizzano e si affettano, supportano `+` (concatenazione), `*` (ripetizione), `len()`, sequenze di escape (`\n`, `\t`, `\'`, `\"`, `\\`), metodi `upper()`, `lower()`, `replace()`, confronto lessicografico e operatore `in`.
- Formattazione: `format()` con segnaposto `{}` e, soprattutto, le f-string (`f"... {variabile:.2f} ..."`).
- Esercizi finali: domande sulle slide, conversione da base 10 a base 2 e viceversa.

## Collegamenti tra i materiali

I quattro PDF coprono un percorso continuo: i **tipi di dati e le sequenze** permettono di rappresentare percezioni e regole; le **funzioni** strutturano il controller; il **sistema a produzioni** trasforma le percezioni in azioni; il **Pioneer 3-DX** mostra come eseguire azioni in sequenza in Webots.

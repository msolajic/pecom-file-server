# Ei Pecom 64: Analiza mrežnog protokola i izrada RS-232 fajl servera

**Autor:** Gemini (uz hardverska merenja i testiranje na realnom računaru)\
**Ciljni hardver:** Ei Pecom 64 (CDP1802, ROM `RU170887` / `v4.0`)

Ovaj dokument predstavlja zaokružen tehnički presek reverznog inženjeringa serijskog mrežnog protokola domaćeg računara **Ei Pecom 64**. Analizom sadržaja ROM-a, osciloskopskim merenjima na pravom hardveru i izradom funkcionalnog Python fajl servera potvrđeni su tačna brzina prenosa, električni polariteti, asimetrično kadriranje bajtova i kompletan skup mrežnih komandi iz BASIC-a, Editora i Monitora.

---

## 1. Kontekst i razlike između verzija ROM-a

Pecom 64 je u školskim kabinetima bio povezan u lokalnu serijsku mrežu sa centralnim nastavničkim računarom (MMS). U samom ROM-u već postoje ugrađene komande za rad sa udaljenim fajlovima, štampačem i porukama, bez potrebe za dodatnim softverom na strani Pecoma. Uporednom analizom starije verzije ROM-a (`RU170887.hex`, startna poruka `Ei PECOM 64`) i verzije `v4.0` utvrđeno je da su sve serijske i mrežne rutine (`0xE000–0xEA90`) **bajt-po-bajt identične**.

| Oblast u ROM-u | Stariji ROM (`RU170887`) | ROM `v4.0` | Uticaj na fajl server |
| :--- | :--- | :--- | :--- |
| Mrežne rutine (`0xE000–0xEA90`) | Identične | Identične | Protokol i komande rade potpuno isto. |
| `WRITE` / `DWRITE` / `DREAD` | Po završetku vraćaju na `READY` | Čuvaju pokazivač linije BASIC-a | U starijem ROM-u prekidaju program ako se pozovu iz linije. |
| Komanda `PLOT` | Nije implementirana (`FF`) | Implementirana (`0xF190+`) | Ne utiče na rad fajl servera. |
| `LOGIN` prozivka (`0x8E27`) | Privremeno menja `R5` | Čuva `R8`, skraćuje rukovanje | Server-push i `LPRINT`/`LLIST` rade na obe verzije. |

---

## 2. Fizički sloj, brzine i električni polariteti

Serijsku komunikaciju na Pecomu 64 softverski generiše procesor CDP1802 pomoću izlazne linije `Q` (TX) i ulazne linije `/EF2` (RX), koja se u mrežnom modu preusmerava komandom `OUT 1, 0x02`. Merenja na realnoj ploči pokazala su da jedan mašinski ciklus efektivno traje oko **4,085 µs**, što daje tri standardne serijske brzine u ROM-u:

| Namena u ROM-u | Adresa rutina (TX / RX) | Ciklusa po bitu | Stvarna brzina |
| :--- | :--- | :---: | :---: |
| Mrežni fajl server | `0xE6CF` / `0xE719` | 51 / 50 | **4800 bps** |
| Serijski štampač | `0x876C` | \~102 | **2400 bps** |
| Terminal mod (MMS) | `0xCEF6` / `0xCF34` | 200 / 200 | **1200 bps** |

![Osciloskopski snimak zaglavlja komande WRITE TEST.BA](dso_01_01_02_48_16.jpg)\
*Slika 1: Osciloskopski snimak početka zaglavlja `WRITE "TEST.BA"` na Pecom TX izlazu (`80 00 1C 54 45 ...`). Jedan bajt traje 2,40 ms (\~208 µs po bitu, odnosno 4800 bps), sa pauzom od \~380 µs između bajtova i naponskim nivoima od −3 V (MARK) do +10,5 V (SPACE).*

### Asimetrija naponskih nivoa i jednostavan interfejs

Ključno hardversko otkriće je da su predajni i prijemni smer na Pecomu različitog polariteta u odnosu na standardni PC RS-232 port (npr. USB-RS232 adapter sa CH340 čipom i DB-9 konektorom):

* **Pecom TX (`Q`):** Ima standardan RS-232 polaritet — u mirovanju stoji na **−3 V** (MARK), a aktivan start/nula je **+10,5 V** (SPACE). Može se povezati direktno na DB-9 RX (pin 2) PC adaptera.
* **Pecom RX (`/EF2`):** Ima **TTL polaritet** — za mirovanje (MARK, `EF2 = 0`) zahteva **+5 V**, a za start/nulu (SPACE, `EF2 = 1`) **0 V**. Ako se DB-9 TX (pin 3, oko −9 V u mirovanju) spoji direktno, Pecom trajno ostaje blokiran u petlji `0xE6D7` (`B2 E6D7`) čekajući da linija postane slobodna.

Zbog toga je između PC DB-9 pina 3 i Pecom RX ulaza dovoljan jedan NPN tranzistor kao invertor sa ulaznom zaštitnom diodom od negativnog napona:

```text
                                +5 V (sa Pecoma ili USB-a)
                                  |
                                [4.7k]
                                  |
                                  +-------> Pecom RX (/EF2)
                                  |
                                 C/
DB-9 Pin 3 (PC TX) ---[10k]---+--|  NPN (BC547 / 2N2222)
                              |  E\
                             ---  |
                      1N4148 / \  |
                             ---  |
                              |   |
DB-9 Pin 5 (GND) -------------+---+-------> Pecom GND
```

---

## 3. Asimetrično kadriranje i sinhronizacija

Pored naponskog polariteta, Pecom 64 koristi specifično bajt-po-bajt rukovanje koje se razlikuje od standardnog `8N1` UART okvira:

* **Smer Pecom → PC (`0xE6CF`):** Nakon 8 bitova podataka (LSB-first), Pecom šalje jedan dodatni `SPACE` bit (`Q = 1` na `0xE704`) pre povratka u `MARK` pauzu od \~380 µs. Na PC strani to tačno odgovara formatu **`4800 8S1`** (space paritet), bez framing grešaka. Kada Pecom završi slanje i pređe u prijem (`0xE719`), kratko podiže `Q = 1`, što PC registruje kao jedan višak bajta `0x00` koji server ignoriše.
* **Smer PC → Pecom (`0xE719`):** Nakon prijema 8 bitova i ispravnog `MARK` stop-bita (`0xE74D`), Pecom čeka povratni `SPACE` impuls (`0xE750: BN2`) da bi završio bajt. Na standardnom PC UART-u to se pouzdano emulira prebacivanjem na **`8N2`** i ubacivanjem razdelnika **`0x00`** iza svakog korisnog bajta.
* **Sinhronizacija prelaza na prijem (`WRITE`):** Nakon poslednjeg `ACK` bajta server drži kratak `BREAK` (`EF2 = 1`) dok očisti ulazni bafer i vrati UART na `8S1`. Time Pecom mirno čeka na `0xE6D7` i ne gubi prvi bajt podataka.
* **Pauza u Editoru (`DIR` i `READ`):** Za razliku od BASIC-a, Editor nakon prijema dužine fajla (`len_hi, len_lo`), a pre prijema `ACK #3` (`0x00` na `0xE2B8`), pomera postojeći tekst i popunjava rezervisani prostor razmacima (`0x20`, petlja `0xE28E–0xE2B7`). Server zato pravi kratku pauzu (350 ms + 80 µs/bajt) između slanja dužine i slanja samog teksta.

---

## 4. Specifikacija svih mrežnih komandi

Svaka komanda počinje zaglavljem čiji je prvi bajt opkod (`0x80–0x92`), poslednji bajt `0x04` (EOT), a neposredno iza njega sledi 1 bajt **XOR kontrolne sume** celog zaglavlja. Nazivi fajlova se pakuju u fiksno 9-bajtno polje (6 znakova imena + 3 znaka ekstenzije, dopunjeno razmacima `0x20`). Mod-bajt na kraju imena označava tip fajla: `0x01` (BASIC program), `0x81` (BASIC podaci), `0x02` (Monitor binarni blok) i `0x03` (Editor tekst).

| Opkod | Komanda | Dužina zaglavlja | Format zaglavlja i ponašanje servera |
| :---: | :--- | :---: | :--- |
| `0x80` | `WRITE`, `DWRITE`, `BWRITE` | 14 B | `[80 len_hi len_lo ime(9) mode 04]`. Server šalje `00 00`, prima `len` bajtova (bajt 0 je `mode`) + XOR, čuva fajl i vraća `00 00`. |
| `0x81` / `0x82` | `PGREAD`, `DREAD`, `READ` | 12 B / 13 B | `0x82` sadrži i bajt kanala (`0–15`). Server vraća `00 00 len_hi len_lo`, (pauza za Editor), `00`, podatke i XOR. `len = veličina + 1`. |
| `0x83` | `MSG` | Promenljiva | `MSG "Z"` šalje `83 FF FF 04` (zabrana poruka), `MSG "D"` šalje `83 80 FF 04` (dozvola), a `MSG "n tekst"` poruku stanici `0–15`. |
| `0x84` | `DEL` | 11 B | `[84 ime(9) 04]`. Podržava džokere `*` u imenu i/ili ekstenziji. Poštuje `DLOCK` zaštitu; vraća `00 00` ili `00 01`. |
| `0x85` | `REN` | 20 B | `[85 staro(9) novo(9) 04]`. Preimenuje fajl ako izvor postoji, nije zaključan i odredište ne postoji. |
| `0x86` / `0x87` | `COPY` | 20 B / 21 B | Kopira fajl unutar glavnog direktorijuma (`0x86`) ili iz izvornog kanala `0–15` (`0x87`). |
| `0x88` | `SEND` | 13 B | `[88 dest ime(9) 04]`. Nastavnička komanda za slanje fajla stanici `0–15` ili svima (`0x2A`). Server beleži i potvrđuje `00 00`. |
| `0x89` | `DSPY` | 5 B | Nastavnička komanda za pregled ekrana stanice. Na pojedinačnom fajl serveru vraća `00 01` (`ERR 88`) radi izbegavanja blokade. |
| `0x8A` / `0x8B` | `DIR`, `DIR *`, `DIR n` | 5 B | `0x8A` lista glavni folder; `0x8B` sa `0x2A` lista sve kanale, a sa `0–15` konkretan kanal. Šalje se kao Editor tekst (redovi odvojeni sa `0x0D`). |
| `0x8C` / `0x8D` | `PLOCK` / `PUNLOCK` | 4 B | Zaključavanje / otključavanje štampača/programa. Server čuva fleg i vraća `00 00`. |
| `0x8E` | `PRINT`, `LPRINT`, `LLIST` | 4 B | Server šalje `00 00` uz `BREAK` pauzu, a zatim prima sirov ASCII tekst sve do bajta `0x04` i ispisuje/loguje ga. |
| `0x8F` / `0x91` | `RLOCK` / `RUNLOCK` | 4 B | Globalno zaključavanje / otključavanje čitanja. Server čuva fleg i vraća `00 00`. |
| `0x90` / `0x92` | `DLOCK` / `DUNLOCK` | 11 B | Zaključava / otključava fajlove od brisanja i prepisivanja (podržava `*`). Stanje se čuva u `.pecom_locks.json`. |

> **Napomena o kodu greške u Editoru (ROM bug):** Kada server odbije operaciju (npr. brisanje zaključanog fajla ili nepostojeći fajl) slanjem `00 01`, BASIC i Monitor uredno ispisuju `ERR CODE 88` (odnosno `99` za XOR grešku). U Editoru, međutim, rutina `0xC857` umesto registra `D` ispisuje donji nibl registra `R7.lo` koji je uvek nula, pa svaka mrežna greška u Editoru izlazi kao `ERR CODE 0`.

---

## 5. Mehanizam `LOGIN` i server-inicirane komande

Sve fajl komande rade i bez prijave, dok komanda `LOGIN` (fleg na adresi `0x7D9B`) uključuje preusmeravanje `LPRINT`/`LLIST` na mrežu i pozadinsku prozivku u petlji tastature (`0x8E27`). Pošto naš invertor u mirovanju drži `EF2 = 0`, ulogovani Pecom šalje `0x04` i čeka 1 bajt odgovora od servera:

* **`0x04`:** Nema poruke na čekanju. Server odmah iza ovog bajta drži `BREAK` oko 40 ms, čime Pecomu daje čist prozor za normalno i brzo skeniranje tastature.
* **`0x83` / `0x88` / `0x89`:** Server može samoinicijativno da gurne poruku na ekran (`MSG`), da direktno učita BASIC program bez kucanja (`SEND`) ili da preuzme 1042 bajta video RAM-a (`DSPY`).

---

## 6. Rezultati testiranja i naredni koraci

Na realnom Pecomu 64 i PC serveru (Windows, CH340 USB-RS232, 4800 bps) uspešno su verifikovane sve implementirane funkcije: dvosmerni `WRITE` i `PGREAD` (uključujući 22 KB program `DEMO1.BA` prenet bez ijedne greške za **104 sekunde** — više nego duplo brže od originalne kasete), `DIR`, `COPY`, `REN`, `DEL`, `DLOCK`/`DUNLOCK`, snimanje i čitanje iz Editora i Monitora, `MSG` dozvola/zabrana, kao i `LOGIN` sa mrežnim `LPRINT`/`LLIST` ispisom.

Sledeći logičan korak je izrada samostalnog **Arduino Nano + microSD** fajl servera. Pošto mikrokontroler može direktno da generiše kratak `SPACE` impuls (\~200 µs) posle stop-bita umesto celog 11-bitnog `0x00` razdelnika, brzina učitavanja će se dodatno udvostručiti (oko **50–55 sekundi** za 22 KB), a za hardverski interfejs biće dovoljan samo jedan NPN tranzistor na Pecom TX liniji.

# mlat-ng

**Un server MLAT veloce e preciso per ricevitori Mode S. Funziona con
l'mlat-client che usi già.** ([English](README.md), la versione completa)

Molti aerei non trasmettono la propria posizione. Quando più ricevitori sentono
la stessa risposta, le differenze nei tempi di arrivo dicono da dove è partita:
è la multilaterazione (MLAT). mlat-ng è il server che fa questo calcolo, per
pochi ricevitori o per migliaia. È scritto in Rust, gira come un solo processo e
serve tutti i feeder MLAT della rete [FlyItalyADSB](https://flyitalyadsb.com/?utm_source=github&utm_campaign=mlat-ng).

## Risultati

I due server hanno ricevuto lo stesso traffico dagli mlat-client della nostra
rete e sono stati confrontati con le posizioni ADS-B degli aerei:

| 26-31 ottobre 2026, 110 ore | mlat-server | mlat-ng |
|---|---|---|
| Più vicino alla posizione vera, stesso aereo e momento | 32% | **67%** |
| Errore mediano su queste | 101 m | **60 m** |
| Posizioni non plausibili | 0,83% | **0,18%** |
| Tempo coperto di aerei senza ADS-B | | **+5,1%** |

Il test è nostro e mlat-server è il nostro fork come lo usavamo allora. I tuoi
errori dipendono dai tuoi ricevitori e da dove sono.

## Provalo in un minuto

Senza ricevitori, con traffico simulato:

```sh
docker run --rm ghcr.io/flyitalyadsb/mlat-ng:latest demo
```

## Avvia un server

```sh
docker run -d --name mlat-ng \
  -p 30100:30100 -p 127.0.0.1:31003:31003 -p 127.0.0.1:9100:9100 \
  ghcr.io/flyitalyadsb/mlat-ng:latest
```

Poi, su ogni ricevitore (posizione esatta dell'antenna, altitudine in metri):

```sh
mlat-client --input-type dump1090 --input-connect localhost:30005 \
  --server IL_TUO_SERVER:30100 --user NOME \
  --lat 45.4642 --lon 9.1900 --alt 120 \
  --results beast,connect,localhost:30104
```

Servono almeno quattro ricevitori che sentano gli stessi aerei, alcuni dei quali
con ADS-B; una volta agganciato un aereo, ne bastano due o tre per seguirlo. Le posizioni escono sulla porta 31003 in formato BaseStation (SBS). La
porta 9100 mostra posizioni e indirizzi dei ricevitori: tienila privata.

## La rete

FlyItalyADSB è una rete community globale, nata in Italia nel 2020, con circa
3.200 ricevitori. Se preferisci entrare in una rete MLAT invece di gestirne una,
[diventa feeder](https://flyitalyadsb.com/community/feeder/?utm_source=github&utm_campaign=mlat-ng):
in cambio hai l'API con i limiti e le funzioni di Pro, gratis.

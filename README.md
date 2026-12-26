# Pont Precor C846i → Zwift (ESP32)

Transforme un vélo stationnaire **Precor C846i** (autoalimenté, port CSAFE) en **home-trainer intelligent Bluetooth** reconnu par Zwift, Rouvy, MyWhoosh, TrainerRoad et les autres applications compatibles FTMS.

- Lit la cadence et le niveau de résistance de la console par le port **CSAFE**.
- Calcule les **watts** à partir du niveau et des RPM (table de calibration relevée sur la console).
- Se présente comme un **home-trainer FTMS** (Indoor Bike) : puissance, cadence et contrôle de la résistance.
- **Mode parcours** : la pente de la route devient un niveau de résistance (1 à 25).
- **Mode ERG** : le niveau est choisi pour tenir la puissance demandée à la cadence actuelle.
- **Vitesses** : les flèches RESISTANCE de la console (ou la page web) décalent le niveau demandé par l'application.
- **Page de suivi** par Wi-Fi, connexion au Wi-Fi de la maison, **mise à jour sans fil** (navigateur ou IDE).
- Remet automatiquement la console en mode CSAFE quand elle se rallume après une pause.

## Matériel

| Pièce | Rôle |
| --- | --- |
| ESP32 (DevKit V1 / ESP32-WROOM-32) | Lit la console, émet en Bluetooth, sert la page web |
| Module MAX3232 avec prise DB9 | Convertit le RS-232 de la console en 3,3 V |
| Câble RJ45 coupé ou adaptateur RJ45 à borniers | Se branche au port CSAFE de la console |
| Chargeur USB 5 V, 1 A | Alimente l'ESP32 (la console ne fournit pas assez de courant) |

## Branchement

ESP32 → MAX3232 :

| ESP32 | MAX3232 |
| --- | --- |
| GPIO16 (RX2) | RXD * |
| GPIO17 (TX2) | TXD * |
| 3V3 | VCC |
| GND | GND |

\* L'étiquetage TXD/RXD varie selon les modules. Si la console reste « MUETTE » sur la page de suivi, inversez ces deux fils.

Port CSAFE (RJ45) → DB9 du MAX3232 :

| RJ45 | Rôle | DB9 |
| --- | --- | --- |
| 4 | La console émet | 3 |
| 3 | La console reçoit | 2 |
| 7 | Masse | 5 |
| 5 | Tension de la console | **Ne pas brancher** |

Série : 9600 bauds, 8N1.

## Installation

1. Arduino IDE 2, carte **esp32** (Espressif) installée.
2. Bibliothèque **NimBLE-Arduino** 2.x (h2zero).
3. **Outils → Carte** : ESP32 Dev Module.
4. **Outils → Partition Scheme** : *Minimal SPIFFS (1.9MB APP with OTA)* (nécessaire pour la mise à jour sans fil).
5. Ouvrir `precor_zwift_bridge/precor_zwift_bridge.ino` et téléverser par USB.

## Utilisation

1. Brancher l'ESP32 **avant** de pédaler.
2. Pédaler **sans toucher la console** : le pont la met en séance CSAFE (IN_USE) tout seul.
3. Dans l'application, appairer **« Precor C846i »** comme Power Source, Cadence et Controllable / Smart trainer.

Si la console part en mode MANUAL (un bouton touché pendant le démarrage), arrêter de pédaler, attendre qu'elle s'éteigne, puis repédaler sans la toucher.

### Page de suivi

- Wi-Fi **Precor-Pont** (mot de passe `precor1234`) → http://192.168.4.1
- Ou, une fois le Wi-Fi maison configuré sur la page → http://precor-pont.local

Elle affiche les watts, les RPM, le niveau, le mode de l'application et l'état de la console, et permet de régler la pente (niveau sur le plat, niveaux par %), les vitesses, le Wi-Fi maison et la mise à jour du programme.

### Mise à jour sans fil

- **Navigateur** : *Croquis → Exporter les binaires compilés*, puis envoyer le `.bin` (sans « bootloader », « partitions » ni « merged » dans le nom) sur `/update`.
- **IDE** : choisir le port réseau `precor-pont` (mot de passe `precor1234`).

## Ce que j'ai appris sur la console C846i

| Commande CSAFE | Résultat |
| --- | --- |
| `0xA5` GETSPEED | Cadence en RPM (`0xA7` GETCADENCE ne répond pas) |
| `0xA9` GETGEAR | Niveau de résistance (1 à 25) |
| `0xA0` GETTWORK | Temps de séance |
| `0xB4` GETPOWER | Ne donne **pas** des watts (valeur trop grossière), d'où la table de calibration |
| `0x29` SETGEAR | Règle la résistance, **seulement en état IN_USE** |
| `0x2D` SETLEVEL, `0x34` SETPOWER | Acceptés mais ignorés |
| `0x82` GOIDLE → `0x83` GOHAVEID → `0x85` GOINUSE | Fait passer la console en IN_USE et lance la séance |

En mode MANUAL ou OFFLINE (séance lancée à la main), la console refuse tout réglage à distance.

## Calibration des watts

Relevée sur l'écran de la console (environ 200 lectures, 40 à 88 RPM). Pour chaque niveau mesuré, watts à 60 et 80 RPM ; entre les deux, `W = W60 × (rpm/60)^n`, et interpolation entre les niveaux.

| Niveau | 60 RPM | 80 RPM |
| --- | --- | --- |
| 1 | 30 | 41 |
| 3 | 56 | 82 |
| 5 | 64 | 116 |
| 8 | 82 | 137 |
| 10 | 102 | 161 |
| 13 | 131 | 225 |
| 15 | 157 | 237 |
| 18 | 190 | 294 |
| 20 | 221 | 338 |
| 23 | 251 | 400 |
| 25 | 287 | 467 |

Écart avec l'affichage de la console : environ 2 à 5 % aux niveaux 1 à 15, 7 à 8 % aux niveaux 18 à 25.

## Outil de diagnostic

`tools/precor_csafe_probe_wifi/` : sonde CSAFE pilotée depuis un téléphone (Wi-Fi « Precor-Sonde »). Elle envoie chaque commande CSAFE et affiche la réponse de la console. Utile pour adapter le pont à un autre modèle Precor.

## Limites

- Pas de « virtual shifting » officiel de Zwift (protocole propriétaire).
- Une seule application connectée à la fois.
- Bluetooth seulement (pas d'ANT+).
- Les watts sont une estimation qui imite le calcul de la console.

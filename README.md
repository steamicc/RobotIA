# Projet RobotIA : Détection de Panneaux (N6Cam & Robot STeaMi)

Bienvenue sur le dépôt officiel du projet de conduite autonome par vision pour le robot 4x4 STeaMi.

Ce projet permet à un robot d'analyser son environnement en temps réel grâce à une intelligence artificielle embarquée (YOLOv8) et de réagir de manière autonome aux panneaux de signalisation routière.

## Résumé du Fonctionnement

1. **Vision :** Une caméra N6Cam (écosystème OpenMV) embarque un modèle IA entraîné sur mesure.
2. **Décision :** La caméra traite le flux vidéo à haute vitesse (>40 FPS), identifie le panneau le plus pertinent et détermine l'action à mener.
3. **Communication :** L'ordre est envoyé au robot via une liaison série (UART) transitant par un câble Jacdac détourné.
4. **Action :** Le microcontrôleur du robot STeaMi intercepte le signal, priorise ses capteurs de sécurité (bumpers), actionne ses moteurs et donne un retour visuel via son bandeau LED Neopixel.

## Matériel Requis

Pour reproduire ce projet, vous aurez besoin de :

* 1x Caméra N6Cam (OpenMV)
* 1x Robot 4x4 STeaMi (équipé d'une carte compatible Arduino)
* 1x Câble Jacdac **( Attention : Le fil 5V doit être impérativement isolé pour protéger la caméra qui fonctionne en 3.3V)**.

## Navigation dans ce dépôt (Où trouver quoi ?)

Ce dépôt est structuré pour une prise en main rapide et une séparation claire entre le code, l'IA et la documentation :

* **[docs/](./docs/)** : Contient le [guide complet de déploiement technique](./docs/guide_deploiement_ia.md) et les ressources pédagogiques annexes. **C'est le dossier à consulter en priorité pour reproduire ou animer le projet.**
* **[src/](./src/)** :
* `openmv_camera/` : Le script `main.py` en MicroPython à flasher sur la caméra.
* `steami_arduino/` : Le code source C++ complet (`.ino`) pour la carte STeaMi.
* **[models/](./models/)** :
* Le modèle `.tflite` (Quantification hybride : Entrée INT8 / Sortie FLOAT32) prêt à être déployé.
* Le Notebook Google Colab ([`YOLOv8.ipynb`](./models/YOLOv8.ipynb)) pour ré-entraîner ou adapter l'IA avec de nouveaux panneaux.

## Démarrage Rapide (Quick Start)

1. Téléchargez le fichier [`network_hybride.tflite`](./models/network_hybride.tflite) situé dans le dossier [`models/`](./models/).
2. Flashez ce fichier dans la mémoire **ROMFS** de la caméra via OpenMV IDE.
3. Déposez le fichier [`main.py`](./src/openmv_camera/main.py) (issu du dossier [`src/openmv_camera/`](./src/openmv_camera/)) sur la caméra.
4. Téléversez le code Arduino (issu du dossier [`src/steami_arduino/`](./src/steami_arduino/)) sur le robot STeaMi.
   Il fonctionne sur les cartes STeaMi V1a, V1b et V1c. Bibliothèques à installer avec le gestionnaire de bibliothèques de l'Arduino IDE : `STeaMi` (écran, boutons et IMU de la carte), `STM32duinoBLE`, `PCF8574` (Rob Tillaart), `VL53L0X` (Pololu), `Adafruit NeoPixel` et `STM32_TimerInterrupt`.
5. Connectez la broche `P4` et le `GND` de la caméra au port Jacdac du robot.
6. Allumez le robot et placez un panneau devant la caméra !
   Le robot avance dès l'allumage. Un appui sur le bouton Menu l'arrête ; pour redonner le pilotage à la caméra, choisissez « Camera » dans le menu avec le joystick, puis validez.

## Financement

Le développement de ce projet a été financé dans le cadre du projet I-NOVMICRO #2.

> Opération soutenue par l'État dans le cadre de l'AMI Compétences et Métiers d'Avenir du Programme France 2030, opéré par la Caisse des Dépôts, avec le soutien de la Région Sud.

<p>
  <img src="https://raw.githubusercontent.com/steamicc/assets/main/financeurs/france-2030.png" alt="France 2030" height="80">
  <img src="https://raw.githubusercontent.com/steamicc/assets/main/financeurs/banque-des-territoires-caisse-des-depots.png" alt="Banque des Territoires – Caisse des Dépôts" height="80">
  <img src="https://raw.githubusercontent.com/steamicc/assets/main/financeurs/region-sud.png" alt="Région Sud" height="80">
  <img src="https://raw.githubusercontent.com/steamicc/assets/main/financeurs/campus-excellence-industrie-du-futur.png" alt="Campus d'excellence Industrie du Futur Sud" height="80">
</p>

## Licence

Le **code** du dépôt (`src/` et `tests/`) est distribué sous la [licence publique générale GNU v3 ou ultérieure](LICENSE) (`GPL-3.0-or-later`), comme les bibliothèques STeaMi.

Les **documents** (`docs/` : guides en Markdown, photos et captures du projet) sont distribués sous licence [Creative Commons Attribution - Partage dans les mêmes conditions 4.0 International](LICENSE-CC-BY-SA-4.0) (CC BY-SA 4.0), comme le [wiki STeaMi](https://wiki.steami.cc). Ne sont pas concernées les images de `docs/images/` qui reproduisent le contenu de tiers ; elles restent soumises aux droits de leurs auteurs :

* `imA.png`, `imB.png`, `imC.png` et `image3.png` : images du jeu de données GTSRB ;
* `imD.png` à `imH.png` : captures de l'interface de Roboflow (`imG.png` et `imH.png` montrent aussi des images GTSRB) ;
* `imI.png` et `imJ.png` : captures de l'interface d'OpenMV IDE.

Le reste du dépôt n'est couvert par aucune de ces deux licences :

* **Modèle (`models/network_hybride.tflite`)** : il est affiné à partir des poids pré-entraînés `yolov8n.pt` d'Ultralytics (cellule d'entraînement de [`models/YOLOv8.ipynb`](./models/YOLOv8.ipynb)). Ces poids sont publiés sous licence AGPL-3.0 ([ultralytics/assets](https://github.com/ultralytics/assets)), comme la bibliothèque `ultralytics` utilisée par le notebook ([LICENSE](https://github.com/ultralytics/ultralytics/blob/main/LICENSE)). La licence du modèle reste à confirmer au regard de cette origine et de celle du jeu de données.
* **Notebook (`models/YOLOv8.ipynb`)** : licence à confirmer ; il s'appuie sur la bibliothèque `ultralytics` (AGPL-3.0).
* **Jeu de données** : images issues de [GTSRB](https://www.kaggle.com/datasets/meowmeowmeowmeowmeow/gtsrb-german-traffic-sign) et de photos du projet, annotées sur Roboflow (voir le [guide de déploiement](./docs/guide_deploiement_ia.md)) ; il n'est pas dans ce dépôt et sa licence reste à confirmer.

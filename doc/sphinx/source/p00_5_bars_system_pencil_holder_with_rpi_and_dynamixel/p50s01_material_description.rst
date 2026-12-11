###########################################################
Description du matériel de la plateforme système 5 barres
###########################################################

.. index:: matériel, Raspberry Pi 5, Dynamixel AX-12A, U2D2

Cette page décrit le matériel électronique du robot : ce qui calcule, ce qui fait bouger les bras, et comment tout est relié et alimenté.

.. figure:: resources/img/real_system_photo.png
   :align: center
   :width: 70%

   Le système 5 barres réel, avec les deux servomoteurs AX-12A en bas.

*************************************
Vue d'ensemble
*************************************

Le robot est piloté par une Raspberry Pi 5 sous Ubuntu et ROS 2.
Elle envoie les consignes d'angle aux deux servomoteurs Dynamixel AX-12A par un convertisseur USB, le U2D2.
Les moteurs ont leur propre alimentation, séparée de celle de la Raspberry Pi.

.. list-table::
   :header-rows: 1
   :widths: 25 35 40

   * - Élément
     - Rôle
     - Liaison
   * - Raspberry Pi 5
     - calcule les trajectoires et le modèle inverse, fait tourner ROS 2
     - USB vers le U2D2
   * - U2D2
     - convertit l'USB en bus Dynamixel TTL
     - câble 3 broches vers les moteurs
   * - U2D2 Power Hub
     - apporte la puissance aux moteurs sur le bus
     - alimentation externe 12 V
   * - 2 × Dynamixel AX-12A
     - entraînent les bras en ``A1`` et ``A5``
     - chaînés sur le même bus

.. TODO Amine : vérifier sur le robot la carte d'interface (U2D2 + Power Hub ?) et l'alimentation des moteurs, puis corriger le tableau si besoin.

*************************************
Raspberry Pi 5
*************************************

La Raspberry Pi 5 est l'ordinateur embarqué du robot.
Elle fait tourner Ubuntu 24.04 et ROS 2 Jazzy, comme le conteneur Docker utilisé en simulation.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Caractéristique
     - Valeur
   * - Processeur
     - Broadcom BCM2712, 4 cœurs Arm Cortex-A76 à 2,4 GHz
   * - Mémoire
     - LPDDR4X, de 1 à 16 Go selon le modèle
   * - USB
     - 2 ports USB 3.0 et 2 ports USB 2.0
   * - Réseau
     - Ethernet Gigabit, Wi-Fi 802.11ac, Bluetooth 5.0
   * - Alimentation
     - 5 V / 5 A par USB-C
   * - Entrées/sorties
     - connecteur GPIO 40 broches

L'alimentation officielle de 27 W est recommandée : avec un chargeur de téléphone classique, la carte peut manquer de courant et limiter ses ports USB.

Documentation : `page produit Raspberry Pi 5 <https://www.raspberrypi.com/products/raspberry-pi-5/>`_ et `fiche technique (product brief) <https://datasheets.raspberrypi.com/rpi5/raspberry-pi-5-product-brief.pdf>`_.

*************************************
Servomoteurs Dynamixel AX-12A
*************************************

Les deux bras sont entraînés par des servomoteurs Dynamixel AX-12A de ROBOTIS.
Un AX-12A regroupe dans un même boîtier un moteur, un réducteur, un capteur de position et une électronique d'asservissement.
On lui envoie une position à atteindre, et il s'asservit tout seul dessus.

.. list-table::
   :header-rows: 1
   :widths: 35 65

   * - Caractéristique
     - Valeur
   * - Tension d'alimentation
     - 9 à 12 V (11,1 V recommandés)
   * - Couple de blocage
     - 1,5 N·m (à 12 V, 1,5 A)
   * - Vitesse à vide
     - 59 tr/min à 12 V, soit environ 6,2 rad/s
   * - Réducteur
     - 254 : 1
   * - Plage de position
     - 0 à 300°, codée de 0 à 1023
   * - Résolution
     - 0,29°
   * - Communication
     - bus TTL half-duplex, protocole Dynamixel 1.0
   * - Débit
     - de 7 843 bit/s à 1 Mbit/s (1 Mbit/s par défaut)
   * - Identifiant
     - de 0 à 253 (1 par défaut)
   * - Masse
     - 54,6 g

Documentation : `e-Manual AX-12A <https://emanual.robotis.com/docs/en/dxl/ax/ax-12a/>`_ et `protocole Dynamixel 1.0 <https://emanual.robotis.com/docs/en/dxl/protocol1/>`_.

Ce que ça implique pour le projet
=================================

- **Résolution** : avec le modèle direct, un pas de 0,29° sur un moteur déplace le stylo de 0,2 à 0,4 mm selon la position des bras. C'est suffisant pour dessiner.
- **Plage** : le moteur couvre 300°, mais les bras ne peuvent pas tout parcourir. Les débattements utiles (``q1`` entre 30° et 170°, ``q4`` entre 10° et 150°) sont donnés dans la page :doc:`p50s02_mechanical_description`.
- **Vitesse** : la simulation limite la vitesse des servos à 6,2 rad/s, la vitesse à vide de l'AX-12A.
- **Identifiants** : les deux moteurs sont sur le même bus, ils doivent donc avoir des identifiants différents. Sortis d'usine, ils ont tous l'identifiant 1.

.. TODO Amine : relever sur le robot les identifiants et le débit configurés (avec Dynamixel Wizard par exemple) et les ajouter ici.

*************************************
Liaison et alimentation des moteurs
*************************************

Le U2D2
=======

Le U2D2 est un petit convertisseur USB de ROBOTIS.
Branché en USB sur la Raspberry Pi, il apparaît sous Linux comme un port série (en général ``/dev/ttyUSB0``).
Côté moteurs, il sort un bus TTL à 3 broches (masse, alimentation, données), celui des AX-12A.

Le U2D2 **n'alimente pas** les moteurs : il ne fait passer que les données.

Documentation : `e-Manual U2D2 <https://emanual.robotis.com/docs/en/parts/interface/u2d2/>`_.

Le U2D2 Power Hub
=================

La carte U2D2 Power Hub se branche sur le U2D2 et injecte la puissance sur le bus.
Elle accepte de 3,5 à 24 V et jusqu'à 10 A, par une prise jack, un connecteur Molex ou un bornier à vis (une seule entrée à la fois).
Pour les AX-12A, on l'alimente en 12 V au plus.

Documentation : `e-Manual U2D2 Power Hub <https://emanual.robotis.com/docs/en/parts/interface/u2d2_power_hub/>`_.

Câblage
=======

Les deux moteurs sont **chaînés** : chaque AX-12A a deux connecteurs TTL, on relie le U2D2 au premier moteur, puis le premier au second.
Ils reçoivent tous les deux les mêmes trames, et chacun ne répond qu'à son identifiant.


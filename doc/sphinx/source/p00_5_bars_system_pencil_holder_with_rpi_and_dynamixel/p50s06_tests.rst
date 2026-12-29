.. _five_bars_tests:

#################################
Tests du système 5 barres
#################################

.. index:: tests, Google Test, unittest, pytest, intégration continue

Les tests vérifient que nos calculs sont justes avant de faire bouger le robot.
Cette page explique ce qu'ils vérifient, à quoi servent les tolérances et comment ils sont lancés.
Le détail des tests du cours sur les modèles direct et inverse est dans la page :doc:`p50s04_kinematics`.

*************************************
Ce que les tests vérifient
*************************************

Le projet contient 35 tests, répartis dans trois paquets :

.. list-table::
   :header-rows: 1
   :widths: 30 12 58

   * - Paquet
     - Tests
     - Ce qu'ils vérifient
   * - ``five_bars_mujoco``
     - 5
     - la simulation elle-même : la boucle est fermée en ``A3``, les moteurs simulés suivent la consigne, une consigne trop grande est limitée
   * - ``five_bars_kinematics``
     - 10 en C++, 12 en Python
     - les modèles direct et inverse, comparés à la simulation
   * - ``five_bars_robot``
     - 8
     - la conversion entre les angles et les positions des AX-12A

Le cours fournissait 25 de ces tests : ceux de la simulation, et ceux des modèles direct et inverse, qui échouaient tant que les modèles n'étaient pas écrits.
Nous en avons ajouté 10 pour le vrai robot :

- 2 tests du mode coude droit retourné, dans ``five_bars_kinematics`` ;
- les 8 tests de conversion des AX-12A, dans ``five_bars_robot``.

*************************************
La simulation comme référence
*************************************

Pour vérifier un modèle, il faut une référence qui n'utilise pas les mêmes équations.
Ici, c'est la simulation MuJoCo : elle ne connaît que les pièces, leurs liaisons et la contrainte qui ferme la boucle en ``A3``.

Pour chaque configuration testée :

#. on envoie ``q1`` et ``q4`` aux moteurs simulés ;
#. on attend que le mécanisme s'arrête ;
#. on lit la position du stylo dans la simulation ;
#. on la compare au résultat de notre fonction.

La simulation peut aussi être fausse.
Deux tests la vérifient donc aussi : dans la configuration de référence, le stylo doit être à la position mesurée sur la CAO à 1 mm près, et les moteurs simulés doivent atteindre la consigne.

*************************************
Les tests que nous avons ajoutés
*************************************

Les tests du cours vérifient les modèles en simulation.
Sur le vrai robot, il y a deux choses en plus : les angles sont convertis en positions pour les moteurs, et le coude droit est retourné.
Nos 10 tests portent sur ces deux points.

Conversion des angles pour les AX-12A
=====================================

Un AX-12A ne reçoit pas un angle mais une position, de 0 à 1023 sur 300°.
Si la conversion est fausse, le bras part au mauvais endroit : c'est donc à vérifier avant de brancher les moteurs.

.. list-table::
   :header-rows: 1
   :widths: 34 66

   * - Test
     - Ce qu'il vérifie
   * - ``test_q_vers_brut``
     - cinq angles donnent la bonne position, par exemple 90° (bras vertical) donne 0 et 142,8° donne 180 ; ce test compte pour cinq
   * - ``test_aller_retour``
     - une position convertie en angle, puis reconvertie, redonne la même position
   * - ``test_zone_morte_au_dela_de_1023``
     - un angle à droite de la verticale donne une position supérieure à 1023, que le moteur ne peut pas atteindre
   * - ``test_sens_et_decalage``
     - la conversion reste juste si un moteur est monté dans l'autre sens ou avec un autre zéro

Le test de la zone morte est important pour la sécurité : c'est grâce à cette valeur trop grande que le nœud ``ax12_node`` refuse la consigne au lieu de l'envoyer au moteur.

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_robot/test/test_ax12.py
   :language: python
   :start-at: def test_aller_retour
   :end-before: def test_sens_et_decalage
   :caption: ``five_bars_robot/test/test_ax12.py`` — aller-retour et zone morte

Nous avons aussi vérifié la conversion sur le robot le 18/12 : pour deux des points testés, les moteurs se sont arrêtés à 2 pas au plus de la position calculée.

Coude droit retourné
====================

Sur le vrai robot, nous dessinons avec le coude droit retourné (option ``flip_a4`` du modèle inverse).
Dans ce mode, ``q4`` dépasse 170° sur les points testés, alors que le moteur simulé est limité à 150°.
On ne peut donc pas utiliser la simulation comme référence.
À la place, on utilise le modèle direct, qui est déjà vérifié par les tests du cours.

.. list-table::
   :header-rows: 1
   :widths: 34 66

   * - Test
     - Ce qu'il vérifie
   * - ``test_forward_of_inverse_is_identity``
     - pour quatre points de la zone de dessin, on calcule les angles avec le modèle inverse, puis le modèle direct redonne le point de départ
   * - ``test_other_assembly_mode``
     - pour un même point, ``q1`` est le même dans les deux modes et ``q4`` est différent : l'option retourne bien le bras droit, et lui seul

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_kinematics/test/test_kinematics.py
   :language: python
   :pyobject: TestInverseKinematicsFlippedA4.test_forward_of_inverse_is_identity
   :dedent:
   :caption: ``five_bars_kinematics/test/test_kinematics.py`` — vérification du coude retourné

*************************************
Les tolérances
*************************************

On ne peut pas demander une égalité exacte : les calculs sont arrondis, et la simulation s'arrête quand le mécanisme est presque immobile.
Chaque test accepte donc un petit écart.
Les tolérances des modèles étaient données avec les tests du cours.
Pour vérifier qu'elles sont adaptées, nous avons relevé le plus grand écart obtenu sur toutes les configurations testées, avec la version Python :

.. list-table::
   :header-rows: 1
   :widths: 46 27 27

   * - Comparaison
     - Tolérance
     - Plus grand écart mesuré
   * - modèle direct et simulation
     - 0,1 mm
     - 5e-11 mm
   * - modèle inverse et simulation
     - 0,001 rad
     - 7e-13 rad
   * - stylo et cible, après déplacement simulé
     - 0,5 mm
     - 6e-9 mm
   * - modèle inverse appliqué au modèle direct
     - 1e-9 rad
     - 7e-16 rad

Les tolérances sont bien plus grandes que les écarts mesurés, donc un arrondi ne fait pas échouer un test.
Elles sont aussi bien plus petites que les erreurs à détecter :

- oublier le décalage du stylo donne une erreur de 26,4 mm ;
- utiliser les cotes théoriques à la place de celles de la CAO donne une erreur de 11 à 17 mm sur les configurations testées.

La tolérance de 0,1 mm est aussi plus petite que ce que le robot peut faire : un pas d'AX-12A (0,29°) déplace le bout d'un bras d'environ 0,4 mm.

Pour les AX-12A, la conversion arrondit l'angle au pas le plus proche.
L'erreur peut donc aller jusqu'à un demi-pas, soit 0,0026 rad : nous avons choisi une tolérance de 0,003 rad.

.. note::

   Ces tests vérifient nos calculs, pas la précision du vrai robot.
   Le jeu dans les liaisons et l'erreur des moteurs ne sont pas simulés.

*************************************
Lancer les tests
*************************************

Depuis le dossier ``mujoco/five_bars_ws``, cette commande compile le projet et lance tous les tests dans le conteneur Docker :

.. code-block:: bash

   docker/start.sh test

La dernière ligne donne le résultat :

.. code-block:: text

   Summary: 37 tests, 0 errors, 0 failures, 0 skipped

``colcon`` annonce 37 tests et non 35, car il compte en plus le lancement du fichier de tests C++ et celui du fichier Python de ``five_bars_kinematics``.

*************************************
Lancement automatique sur GitHub
*************************************

Les tests sont aussi lancés par GitHub à chaque pull request vers ``rolling``, puis après chaque fusion.
Le fichier ``.github/workflows/tests.yml`` construit l'image Docker du projet, compile le code et lance les tests :

.. literalinclude:: ../../../../.github/workflows/tests.yml
   :language: yaml
   :start-at: # L'image copie src/
   :caption: ``.github/workflows/tests.yml`` — construction de l'image et lancement des tests

GitHub utilise le même Dockerfile que nous, donc un test qui passe sur nos ordinateurs doit aussi passer là-bas.

La branche ``rolling`` est protégée : une pull request ne peut être fusionnée que si les tests passent et si un autre membre du groupe l'a approuvée.
Le principe de l'intégration continue est expliqué dans la page :ref:`create_ci_for_tests`.

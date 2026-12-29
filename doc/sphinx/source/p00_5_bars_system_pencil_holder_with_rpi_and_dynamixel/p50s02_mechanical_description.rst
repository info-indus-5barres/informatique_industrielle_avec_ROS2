.. _mechanical_description:

########################################################
Description mécanique de la plateforme système 5 barres
########################################################

.. index:: système 5 barres, géométrie, notations

Notre robot est un système 5 barres qui dessine sur une feuille.
Cette page décrit sa géométrie et les notations que nous utilisons dans tout le projet.

*************************************
Présentation du mécanisme
*************************************

Le système 5 barres est un mécanisme plan à deux degrés de liberté.
Il est formé de cinq segments reliés par des liaisons pivots d'axes parallèles : le bâti, deux bras et deux avant-bras.

Les deux moteurs Dynamixel AX-12A sont fixés sur le bâti, en ``A1`` et ``A5``.
Chaque moteur entraîne un bras.
Les deux avant-bras ne sont pas motorisés, ils se rejoignent en ``A3`` où la chaîne se referme.
Le stylo est fixé sur l'avant-bras gauche, un peu décalé par rapport à ``A3``.

En commandant les deux moteurs, on déplace le stylo dans le plan de la feuille.

.. figure:: resources/img/schema_cinematique.svg
   :align: center
   :width: 70%

   Schéma cinématique du système 5 barres.

*************************************
Repère et notations
*************************************

Repère de travail
=================

Toutes les positions sont données dans le repère ``R0`` du schéma cinématique :

- l'origine est en ``A1``, sur l'axe du moteur gauche ;
- ``x0`` va de ``A1`` vers ``A5`` ;
- ``y0`` va vers le stylo ;
- ``z0`` est vers le haut, parallèle aux axes des pivots.

Dans le code, les longueurs sont en mètres et les angles en radians.
Dans cette page, nous les donnons en millimètres et en degrés pour que ce soit plus lisible.

Longueurs
=========

.. list-table::
   :header-rows: 1
   :widths: 15 20 45 20

   * - Notation
     - Segment
     - Rôle
     - Valeur
   * - ``l0``
     - ``A1A5``
     - bâti, entre les axes des deux moteurs
     - 137,98 mm
   * - ``l1``
     - ``A1A2``
     - bras gauche, entraîné par le moteur gauche
     - 80 mm
   * - ``l2``
     - ``A2A3``
     - avant-bras gauche, porte le stylo
     - 157 mm
   * - ``l3``
     - ``A4A3``
     - avant-bras droit
     - 147 mm
   * - ``l4``
     - ``A5A4``
     - bras droit, entraîné par le moteur droit
     - 79 mm

Angles commandés
================

Les deux angles commandés sont ``q1`` et ``q4``.
Ce sont des angles **absolus**, mesurés par rapport à ``x0`` :

- ``q1`` est l'angle du bras gauche ``A1A2`` ;
- ``q4`` est l'angle du bras droit ``A5A4``.

Les angles aux pivots ``A2``, ``A3`` et ``A4`` ne sont pas commandés.
Ils dépendent de ``q1`` et ``q4``, parce que la chaîne doit rester fermée.

Position du stylo
=================

Le stylo n'est pas en ``A3``, il est fixé sur l'avant-bras gauche.
Sa position est donnée dans un repère lié à cet avant-bras :

- l'origine est en ``A3`` ;
- ``x2`` va de ``A2`` vers ``A3`` ;
- ``y2`` est à gauche de l'avant-bras (``y2 = z0 ^ x2``).

Dans ce repère, le stylo est à ``pen_dx = -16 mm`` et ``pen_dy = +21 mm`` : 16 mm avant ``A3`` le long de l'avant-bras, et 21 mm vers l'extérieur.

.. note::

   Si on confond le stylo avec ``A3``, on se trompe de :math:`\sqrt{16^2 + 21^2} \approx 26{,}4` mm sur la position du stylo.
   Les tests du modèle direct détectent cette erreur.

*************************************
Pourquoi les cotes de la CAO
*************************************

Les longueurs du tableau sont celles mesurées sur la CAO fournie.
Elles ne sont pas égales aux cotes théoriques du schéma d'origine du cours (``l1 = l4 = 80 mm``, ``l2 = l3 = 146,3 mm``).
Avec les cotes théoriques, les pièces 3D ne se referment pas en ``A3``.
C'est pour ça que la simulation, l'URDF et les tests utilisent les cotes de la CAO.

Ces valeurs sont écrites à un seul endroit, le fichier ``geometry.yaml`` du paquet ``five_bars_description`` :

.. literalinclude:: ../../../../mujoco/five_bars_ws/src/five_bars_description/config/geometry.yaml
   :language: yaml
   :lines: 14-39
   :caption: ``five_bars_description/config/geometry.yaml`` — la géométrie utilisée par tout le projet

Le modèle MuJoCo et l'URDF sont générés à partir de ce fichier.
Pour utiliser les cotes mesurées sur notre robot, il suffit de modifier ce fichier puis de relancer ``tools/generate_models.py``.

*******************************************
Configuration de référence et débattements
*******************************************

Configuration de référence
==========================

Au démarrage de la simulation, le robot est dans la position de l'assemblage CAO : ``q1 = 90°`` et ``q4 = 65,92°``.
Le stylo est alors en (73,45 mm ; 202,20 mm) dans ``R0``.
C'est cette position que vérifie le test ``test_home_pen_position_matches_cad``.

Débattements
============

En simulation, les angles des moteurs sont limités :

- ``q1`` entre 30° et 170° ;
- ``q4`` entre 10° et 150°.

Ces limites sont dans ``geometry.yaml`` (section ``limits``).

Sur le vrai robot, la plage est différente.
Un AX-12A tourne sur 300°, et les 60° restants sont une zone morte.
Avec notre montage, elle est juste à droite de la verticale pour les deux moteurs.
Nous avons mesuré, en tournant les bras à la main :

- ``q1`` : toute la plage du moteur, soit 300° à partir de la verticale en tournant vers la gauche ;
- ``q4`` : de 90° à 280° environ, puis le bras est bloqué mécaniquement.

C'est pour cette raison que le vrai robot dessine avec le coude droit retourné, voir :ref:`flipped_elbow`.

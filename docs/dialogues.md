# Dialogues et Scenarios

L'interaction entre Pepper et l'utilisateur est structuree en un **scenario a quatre phases**, orchestre par le noeud `pepper_biblio_master`. Chaque phase s'appuie sur des fichiers de dialogue **QiChat** (`.top`) charges dynamiquement sur le robot, qui gerent la reconnaissance vocale et la synthese vocale en francais.

!!! note "Remarque sur les diagrammes de sequence"
    Les phrases affichees dans les diagrammes de sequence ci-dessous sont **raccourcies par souci de lisibilite**. Pour consulter les phrases exactes prononcees par Pepper, referez-vous aux codes sources QiChat complets disponibles en bas de cette page dans les blocs depliables.

## Vue d'Ensemble du Scenario

```mermaid
stateDiagram-v2
    [*] --> Phase1_Accueil : Lancement du systeme
    Phase1_Accueil --> Phase2_Navigation : Livre choisi (ALMemory)
    Phase2_Navigation --> Phase3_Confirmation : Bouton Y du joystick
    Phase3_Confirmation --> Phase3_Confirmation : Mauvais livre (reboucle)
    Phase3_Confirmation --> Phase4_QA : Bon livre confirme 
    Phase4_QA --> Phase4_QA : Autre question (boucle)
    Phase4_QA --> [*] : Fin de la conversation

    state Phase1_Accueil {
        [*] --> Salutation
        Salutation --> DemandeOuiNon
        DemandeOuiNon --> DemandeTitre : Oui
        DemandeOuiNon --> AuRevoir : Non
        DemandeTitre --> LivreEnregistre
    }

    state Phase4_QA {
        [*] --> QuestionOuiNon
        QuestionOuiNon --> ChoixCategorie : Oui
        ChoixCategorie --> RechercheJSON
        RechercheJSON --> LectureReponse
        LectureReponse --> AutreQuestion
        AutreQuestion --> ChoixCategorie : Oui
        AutreQuestion --> FinQA : Non
    }
```

## Les Trois Livres Disponibles

=== "Le Bon Gros Geant"

    | Champ | Valeur |
    |-------|--------|
    | **Auteur** | Roald Dahl |
    | **Date de publication** | 1982 (VO), 1984 (VF) |
    | **Cle interne** | `le_bon_gros_geant` |
    | **Resume** | L'histoire de Sophie, une petite fille orpheline enlevee par un geant amical. Contrairement aux autres geants qui devorent les enfants, le Bon Gros Geant souffle des reves dans leurs oreilles. Ensemble, ils vont demander l'aide de la Reine d'Angleterre pour arreter les mechants geants. |
    | **Personnages** | Sophie, le Bon Gros Geant, les neuf vilains geants, la Reine d'Angleterre |

=== "L'Univers des Codes Secrets"

    | Champ | Valeur |
    |-------|--------|
    | **Auteur** | Herve Lehning |
    | **Date de publication** | 13 juin 2012 |
    | **Cle interne** | `codes_secrets` |
    | **Resume** | Un ouvrage qui explore l'histoire des codes secrets de l'Antiquite a Internet. Il explique la cryptographie, la steganographie, et des exemples historiques comme la machine Enigma ou la securite de nos smartphones. |
    | **Personnages** | Documentaire : grands mathematiciens et espions historiques |

=== "Les Montagnes de la Demence"

    | Champ | Valeur |
    |-------|--------|
    | **Auteur** | Howard Phillips Lovecraft |
    | **Date de publication** | 1936, dans le magazine *Astounding Stories* |
    | **Cle interne** | `lovecraft` |
    | **Resume** | L'expedition scientifique du professeur William Dyer en Antarctique en 1930. Apres la disparition tragique d'une partie de son equipe, il decouvre une immense cite glaciaire terrifiante, batie par des creatures tres anciennes. |
    | **Personnages** | Le geologue William Dyer, l'etudiant Danforth, le biologiste Lake, les Choses Tres Anciennes |

---

## Phase 1 -- Accueil (`library_welcome.top`)

La premiere phase gere l'accueil de l'utilisateur et l'identification du livre recherche. Le dialogue est charge et active au demarrage du systeme par la methode `load_topics()` du noeud master.

### Concepts QiChat

Les concepts definissent les groupes de mots et expressions que Pepper peut reconnaitre :

!!! example "Concepts de reconnaissance vocale"

    | Concept | Mots reconnus |
    |---------|---------------|
    | `~salutation` | bonjour, salut, coucou, "hey pepper", "salut pepper" |
    | `~oui` | oui, ouais, "s'il te plait", exact, affirmatif, "je veux bien" |
    | `~non` | non, "non merci", "pas besoin", "je regarde juste" |
    | `~hesitation` | "je ne sais pas", "aucune idee", euh, "je cherche" |
    | `~livre_bgg` | "le bon gros geant", "bon gros geant", "geant" |
    | `~livre_codes` | "l'univers des codes secrets", "codes secrets", "les codes" |
    | `~livre_demence` | "les montagnes de la demence", "montagnes de la demence", "demence" |

### Diagramme de Sequence -- Phase 1

```mermaid
sequenceDiagram
    participant U as Utilisateur
    participant P as Pepper (QiChat)
    participant M as pepper_biblio_master
    participant D as ALMemory / Data Stream

    Note over M: load_topics() charge :<br/>library_welcome.top (actif)<br/>library_qa.top (inactif)

    U->>P: "Bonjour !"
    P->>U: "Bonjour ! Je suis Pepper, votre assistant<br/>de bibliotheque. Cherchez-vous un livre ?"

    alt L'utilisateur dit OUI
        U->>P: "Oui"
        P->>U: "Tres bien. Dites-moi simplement le titre."
        U->>P: "Le Bon Gros Geant"
        P-->>D: $pepperbiblio_current_book = "le_bon_gros_geant"
        D-->>M: /book_chosen_topic ("le_bon_gros_geant")
        Note over M: self.current_book = "le_bon_gros_geant"
        P->>U: "J'ai trouve ! Suivez-moi, on y va."
        Note over M: En attente du signal /biblio_switch...
    else L'utilisateur dit NON
        U->>P: "Non"
        P->>U: "D'accord ! Bonne visite et a bientot."
    else L'utilisateur hesite
        U->>P: "Euh, je ne sais pas..."
        P->>U: "Prenez votre temps. Allez voir<br/>nos nouveautes a l'entree !"
    else Incomprehension (fallback)
        U->>P: (phrase non reconnue)
        P->>U: "Pardon, je n'ai pas compris.<br/>Cherchez-vous un livre ?"
        U->>P: "Oui"
        P->>U: "D'accord. Quel est le titre ?"
        U->>P: (titre du livre)
        P-->>D: $pepperbiblio_current_book = "..."
    end
```

### Mecanisme de Retry

Le dialogue d'accueil integre un systeme de relance a plusieurs niveaux. Si Pepper ne comprend pas le titre du livre, il demande a l'utilisateur de repeter (niveaux `u2`, `u3`). Apres deux echecs consecutifs, Pepper redirige poliment l'utilisateur vers l'accueil de la bibliotheque :

```
u2:(*) Je n'ai pas bien compris le titre. Pouvez-vous repeter ?
    u3:(*) Decidement, j'ai du mal aujourd'hui.
           Demandez a mes collegues a l'accueil.
```

---

## Phase 2 -- Navigation (Teleoperation)

Pendant cette phase, aucun nouveau dialogue n'est active. L'operateur guide physiquement le robot vers l'emplacement du livre a l'aide du joystick. Lorsque Pepper est arrive devant l'etagere, l'operateur appuie sur le bouton Y pour declencher la phase suivante.

### Diagramme de Sequence -- Phase 2

```mermaid
sequenceDiagram
    participant O as Operateur
    participant J as Joystick
    participant T as pepper_teleop
    participant R as Pepper Robot
    participant M as pepper_biblio_master
    participant V as pepper_vision

    loop Deplacement vers le livre
        J->>T: /joy (axes[0], axes[1])
        T->>R: /cmd_vel (linear.x, angular.z)
    end

    Note over O: Le robot est arrive a l'etagere

    O->>J: Appui bouton Y
    J->>T: buttons[3] = 1 (front montant(0,1))
    T->>M: /biblio_switch ("switch")
    T->>V: /biblio_switch ("switch")

    Note over V: Reset last_recognized = None
    Note over M: on_switch_received()<br/>Charge library_confirm.top
```


## Phase 3 -- Confirmation Visuelle (`library_confirm.top`)

A la reception du signal `"switch"`, le noeud master charge **dynamiquement** le dialogue de confirmation (`library_confirm.top`). Ce dialogue est pilote par des evenements memoire ecrits par le noeud master en reaction aux resultats du noeud de vision.

### Diagramme de Sequence -- Phase 3

```mermaid
sequenceDiagram
    participant U as Utilisateur
    participant P as Pepper (QiChat)
    participant M as pepper_biblio_master
    participant V as pepper_vision
    participant C as Camera Frontale

    M->>M: load_confirm_topic()
    M->>P: set_memory("pepperbiblio_confirm_start", "1")
    P->>U: "Nous sommes arrives. Montrez-moi<br/>la couverture du livre."

    loop Analyse en temps reel
        C->>V: /camera/front/image_raw
        V->>V: Pipeline SIFT
    end

    V->>M: /pepperbiblio_vision_book ("le_bon_gros_geant")

    alt Correspondance (vision == current_book)
        Note over M: waiting_for_vision = False
        M->>P: set_memory("pepperbiblio_confirm_ok", "1")
        P->>U: "Parfait, c'est bien le bon livre !"
        Note over M: Timer 3 secondes
        Note over M: delayed_qa_switch()
        M->>M: switch_to_qa_mode()
    else Mauvais livre (vision != current_book)
        M->>P: set_memory("pepperbiblio_confirm_error", "1")
        P->>U: "Ce n'est pas le livre que nous<br/>cherchons. Montrez-moi un autre."
        Note over M: Reste en attente (boucle)
    end
```

### Evenements du Dialogue de Confirmation

Le fichier `library_confirm.top` fonctionne entierement par evenements memoire, sans reconnaissance vocale de l'utilisateur :

| Evenement | Declencheur | Action du robot |
|-----------|-------------|-----------------|
| `e:pepperbiblio_confirm_start` | Noeud master (arrivee) | "Montrez-moi la couverture du livre..." |
| `e:pepperbiblio_confirm_ok` | Noeud master (vision OK) | "Parfait, c'est bien le bon livre !" |
| `e:pepperbiblio_confirm_error` | Noeud master (vision KO) | "Ce n'est pas le bon livre, montrez-moi un autre." |

!!! info "Timer de transition"
    Apres une confirmation positive, le noeud master attend **3 secondes** via `create_timer(3.0, delayed_qa_switch)` avant de basculer en mode Q&A. Ce delai permet a Pepper de terminer sa phrase de confirmation avant que le dialogue suivant ne prenne le relais.

---

## Phase 4 -- Questions-Reponses (`library_qa.top`)

Le dialogue Q&A permet a l'utilisateur de poser des questions sur le livre confirme. Le noeud master recherche les reponses dans le fichier `books_dataset.json` et les injecte dans la memoire de Pepper pour que le robot les enonce a haute voix.

### Categories de Questions

| Concept QiChat | Cle JSON | Exemples de phrases reconnues |
|----------------|----------|-------------------------------|
| `~q_auteur` | `auteur` | "l'auteur", "qui l'a ecrit", "ecrivain" |
| `~q_resume` | `resume` | "le resume", "de quoi ca parle", "l'histoire" |
| `~q_date` | `date_de_publication` | "la date", "quand est-il sorti", "l'annee" |
| `~q_persos` | `personnages` | "les personnages", "protagonistes", "acteurs" |

### Diagramme de Sequence -- Phase 4

```mermaid
sequenceDiagram
    participant U as Utilisateur
    participant P as Pepper (QiChat)
    participant M as pepper_biblio_master
    participant DB as books_dataset.json

    Note over M: switch_to_qa_mode()<br/>Desactive accueil + confirmation<br/>Active library_qa.top

    M->>P: set_memory("pepperbiblio_start", "1")
    P->>U: "Alors, avez-vous une question<br/>sur ce livre ?"

    alt L'utilisateur dit OUI
        U->>P: "Oui"
        P-->>P: $pepperbiblio_ask = 1
    else L'utilisateur dit NON
        U->>P: "Non"
        P->>U: "D'accord, j'espere vous avoir aide.<br/>Bonne lecture et bonne journee !"
        Note over P: ^goto(FIN)
    else Incomprehension (fallback)
        U->>P: (phrase non reconnue)
        P->>U: "Pardon, avez-vous une question<br/>sur ce livre ?"
        alt Oui
            U->>P: "Oui"
            P-->>P: $pepperbiblio_ask = 1
        else Non
            U->>P: "Non"
            Note over P: ^goto(FIN)
        else 2e incomprehension
            U->>P: (non reconnu)
            P->>U: "Pas de probleme, je vous<br/>laisse tranquille."
            Note over P: ^goto(FIN)
        end
    end

    loop Boucle Questions-Reponses
        P->>U: "Que voulez-vous savoir ? L'auteur,<br/>le resume, la date ou les personnages ?"

        alt Categorie reconnue
            U->>P: "Le resume"
            P-->>M: /book_query_topic ("resume")
        else Incomprehension
            U->>P: (non reconnu)
            P->>U: "Je n'ai pas compris. Le resume,<br/>l'auteur, la date ou les personnages ?"
            U->>P: "L'auteur"
            P-->>M: /book_query_topic ("auteur")
        end

        Note over M: on_query_asked()

        alt Information trouvee
            M->>DB: books_data["le_bon_gros_geant"]["resume"]
            DB-->>M: "C'est l'histoire de Sophie..."
            M->>P: set_memory("pepperbiblio_answer", "C'est l'histoire...")
            P->>U: (lit la reponse a haute voix)
        else Information non disponible
            M->>P: set_memory("pepperbiblio_error", "1")
            P->>U: "Je n'ai malheureusement pas<br/>cette information pour ce livre."
        end

        P-->>P: $pepperbiblio_autre = 1
        P->>U: "Avez-vous une autre question<br/>sur ce livre ?"

        alt Oui
            U->>P: "Oui"
            P-->>P: $pepperbiblio_ask = 1
        else Non
            U->>P: "Non"
            Note over P: ^goto(FIN)
        end
    end

    P->>U: "D'accord, j'espere vous avoir aide.<br/>Bonne lecture et bonne journee !"
```

### Mecanisme de la Boucle Q&A

La boucle fonctionne grace a un enchainement d'evenements memoire :

1. Le master ecrit `pepperbiblio_start = 1` :material-arrow-right: le dialogue demande "Alors, avez-vous une question sur ce livre ?"
2. L'utilisateur dit "Oui" :material-arrow-right: le dialogue ecrit `$pepperbiblio_ask = 1`. S'il dit "Non" :material-arrow-right: `^goto(FIN)` (fin immediate)
3. L'evenement `e:pepperbiblio_ask` demande la categorie de question
4. L'utilisateur choisit :material-arrow-right: le dialogue ecrit `$pepperbiblio_query = "resume"`
5. Le master recoit `/book_query_topic`, recherche dans le JSON, injecte la reponse via `pepperbiblio_answer`
6. L'evenement `e:pepperbiblio_answer` lit et enonce la reponse
7. Le dialogue ecrit `$pepperbiblio_autre = 1` :material-arrow-right: "Avez-vous une autre question sur ce livre ?"
8. Retour a l'etape 3 si l'utilisateur dit "Oui", sinon sortie vers `%FIN`

---

## Gestion des Transitions

Le noeud master gere les transitions entre phases en activant et desactivant dynamiquement les dialogues :

```mermaid
sequenceDiagram
    participant M as pepper_biblio_master

    Note over M: Demarrage
    M->>M: load_topics()
    Note over M: library_welcome.top = ACTIF<br/>library_qa.top = CHARGE (inactif)

    Note over M: Signal /biblio_switch recu
    M->>M: load_confirm_topic()
    Note over M: library_confirm.top = ACTIF

    Note over M: Confirmation visuelle OK + timer 3s
    M->>M: switch_to_qa_mode()
    Note over M: library_welcome.top = DESACTIVE<br/>library_confirm.top = DESACTIVE<br/>library_qa.top = ACTIVE

    Note over M: Arret (Ctrl+C)
    M->>M: cleanup()
    Note over M: Tous les topics = DECHARGES
```

## Recapitulatif des Fichiers de Dialogue

| Fichier | Phase | Charge par | Activation | Declencheur |
|---------|-------|-----------|-----------|-------------|
| `library_welcome.top` | 1 -- Accueil | `load_topics()` | Immediate | Salutation de l'utilisateur |
| `library_confirm.top` | 3 -- Confirmation | `load_confirm_topic()` | Immediate | `e:pepperbiblio_confirm_start` |
| `library_qa.top` | 4 -- Q&A | `load_topics()` | Differee (`switch_to_qa_mode()`) | `e:pepperbiblio_start` |

??? info "Code source -- library_welcome.top"

    ```
    topic: ~biblio_intro()
    language: frf

    concept:(salutation) [bonjour salut coucou "hey pepper" "salut pepper"]
    concept:(oui) [oui ouais "s'il te plait" exact affirmatif "c'est ca" "je veux bien"]
    concept:(non) [non "non merci" "pas besoin" "je regarde juste" "pas du tout"]
    concept:(hesitation) ["je ne sais pas" "aucune idee" "euh" "je cherche"]

    concept:(livre_bgg) ["le bon gros geant" "bon gros geant" "geant"]
    concept:(livre_codes) ["l'univers des codes secrets" "codes secrets" "les codes"]
    concept:(livre_demence) ["les montagnes de la demence" "montagnes de la demence" "demence"]

    u:(~salutation) Bonjour ! Je suis Pepper, votre assistant. Cherchez-vous un livre ?
        u1:(~oui) Tres bien. Dites-moi simplement le titre.
            u2:(~livre_bgg) $pepperbiblio_current_book=le_bon_gros_geant J'ai trouve ! Suivez-moi.
            u2:(~livre_codes) $pepperbiblio_current_book=codes_secrets J'ai trouve ! Suivez-moi.
            u2:(~livre_demence) $pepperbiblio_current_book=lovecraft J'ai trouve ! Suivez-moi.
            u2:(*) Je n'ai pas bien compris. Pouvez-vous repeter ?
                u3:(...) ...
        u1:(~non) D'accord, bonne visite !
        u1:(~hesitation) Prenez votre temps.
        u1:(*) Pardon, je n'ai pas compris. Cherchez-vous un livre ?
            u2:(...) ...
    ```

??? info "Code source -- library_confirm.top"

    ```
    topic: ~biblio_confirm()
    language: frf

    u:(e:pepperbiblio_confirm_start) Nous sommes arrives. Montrez-moi la couverture du livre.
    u:(e:pepperbiblio_confirm_ok) Parfait, c'est bien le bon livre !
    u:(e:pepperbiblio_confirm_error) Ce n'est pas le bon livre, montrez-moi un autre.
    ```

??? info "Code source -- library_qa.top"

    ```
    topic: ~book_qa()
    language: frf

    concept:(q_resume) [resume "de quoi ca parle" histoire "raconte-moi" "le sujet"]
    concept:(q_auteur) [auteur "qui l'a ecrit" "qui est l'auteur" ecrivain]
    concept:(q_date) [date "date de publication" "quand est-il sorti" annee]
    concept:(q_persos) [personnages "qui sont les personnages" acteurs protagonistes]

    u:(e:pepperbiblio_start) Avez-vous une question sur ce livre ?
        u1:(~oui) $pepperbiblio_ask=1
        u1:(~non) ^goto(FIN)

    u:(e:pepperbiblio_ask) L'auteur, le resume, la date ou les personnages ?
        u1:(~q_auteur) $pepperbiblio_query=auteur
        u1:(~q_resume) $pepperbiblio_query=resume
        u1:(~q_date) $pepperbiblio_query=date_de_publication
        u1:(~q_persos) $pepperbiblio_query=personnages

    u:(e:pepperbiblio_answer) $pepperbiblio_answer $pepperbiblio_autre=1
    u:(e:pepperbiblio_error) Information non disponible. $pepperbiblio_autre=1

    u:(e:pepperbiblio_autre) Autre question ?
        u1:(~oui) $pepperbiblio_ask=1
        u1:(~non) ^goto(FIN)

    proposal: %FIN Bonne lecture et bonne journee !
    ```

/*  
 * Implémentation de l'algorithme de Dijkstra
 *
 *  Representation : Ensemble d'adjacence avec des indices 
 *      ArbreMap  -> std::map
 *      Tableau   -> std::vector
 *      Monceau   -> std::priority_queue
 */

#include <cassert>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <queue>
#include <string>
#include <utility>
#include <vector>

using namespace std;

template <class S, class A>
class Graphe {
  public:
    void ajouterSommet(const S& s);
    void ajouterArete(const S& a, const S& b, const A& etiquette);           // a -> b
    void ajouterAreteNonOrientee(const S& a, const S& b, const A& etiquette); // a <-> b

    // Calcule l'arbre des plus courts chemins a partir de « depart ».
    // distances[i] : distance minimale de depart vers le sommet d'indice i
    // parents[i]   : indice du parent de i dans l'arbre (-1 = indefini)
    // ordre        : ordre dans lequel les sommets sortent de Q (ligne 8)
    void dijkstra(const S& depart, vector<A>& distances, vector<int>& parents,
                  vector<int>& ordre) const;

    // Remonte les parents a partir de « arrivee » pour reconstruire le chemin.
    vector<S> extraireChemin(const vector<int>& parents, const S& arrivee) const;

    int nbSommets() const { return (int)sommets.size(); }
    const S& sommet(int i) const { return sommets[i].s; }
    int indice(const S& s) const;

    static A infini() { return numeric_limits<A>::max(); }

  private:
    struct Sommet {
        Sommet(const S& s_) : s(s_) {}
        S s;                       // pour traduire indice -> objet S
        map<int, A> aretesSortantes; // cle = indice du sommet d'arrivee, valeur = poids
    };
    map<S, int> indices;     // pour traduire S -> indice
    vector<Sommet> sommets;  // les sommets, accessibles par indice
};


// Construction du graphe 

template <class S, class A>
void Graphe<S, A>::ajouterSommet(const S& s) {
    assert(indices.count(s) == 0);
    int i = (int)sommets.size();
    indices[s] = i;
    sommets.push_back(Sommet(s));
}

template <class S, class A>
void Graphe<S, A>::ajouterArete(const S& a, const S& b, const A& etiquette) {
    int ia = indice(a);
    int ib = indice(b);
    sommets[ia].aretesSortantes[ib] = etiquette;
}

template <class S, class A>
void Graphe<S, A>::ajouterAreteNonOrientee(const S& a, const S& b, const A& etiquette) {
    ajouterArete(a, b, etiquette);
    ajouterArete(b, a, etiquette);
}

template <class S, class A>
int Graphe<S, A>::indice(const S& s) const {
    auto it = indices.find(s);
    assert(it != indices.end()); // le sommet doit exister
    return it->second;
}

template <class S, class A>
void Graphe<S, A>::dijkstra(const S& depart, vector<A>& distances, vector<int>& parents,
                            vector<int>& ordre) const {
    int n = nbSommets();
    int s = indice(depart);

    distances.assign(n, infini());
    parents.assign(n, -1);
    ordre.clear();

    
    distances[s] = 0;

    //file prioritaire 
    typedef pair<A, int> Element;
    priority_queue<Element, vector<Element>, greater<Element>> Q;
    for (int i = 0; i < n; i++)
        Q.push(Element(distances[i], i));

    while (!Q.empty()) {
        //enlever le sommet v ayant la plus petite distance
        A dv = Q.top().first;
        int v = Q.top().second;
        Q.pop();

        if (dv > distances[v]) continue;

        if (distances[v] == infini()) break;

        ordre.push_back(v);

        // pour toute arête sortante e = (v, w)
        for (const auto& arete : sommets[v].aretesSortantes) {
            int w = arete.first;
            const A& poids = arete.second;

            
            A d = distances[v] + poids;

            
            if (d < distances[w]) {
                parents[w] = v;            
                distances[w] = d;          
                Q.push(Element(d, w));     
            }
        }
    }
}

// ---------------------------------------------------------------------------
// Reconstruction du chemin : on remonte les parents, puis on inverse
// ---------------------------------------------------------------------------

template <class S, class A>
vector<S> Graphe<S, A>::extraireChemin(const vector<int>& parents, const S& arrivee) const {
    vector<S> inverse;
    int courant = indice(arrivee);
    while (courant != -1) {
        inverse.push_back(sommets[courant].s);
        courant = parents[courant];
    }
    return vector<S>(inverse.rbegin(), inverse.rend());
}

struct Attendu {
    string sommet;
    int distance; // -1 = +infini
    string parent; // "-" = indefini
};

void tester(const string& titre, const Graphe<string, int>& g, const string& depart,
            const vector<Attendu>& attendus) {
    vector<int> distances, parents, ordre;
    g.dijkstra(depart, distances, parents, ordre);

    cout << "=== " << titre << " (depart : " << depart << ") ===\n";
    cout << "Ordre de sortie de Q : ";
    for (int i : ordre) cout << g.sommet(i) << ' ';
    cout << "\n";

    bool toutBon = true;
    for (const Attendu& a : attendus) {
        int i = g.indice(a.sommet);
        bool inf = distances[i] == Graphe<string, int>::infini();
        string dist = inf ? "+inf" : to_string(distances[i]);
        string par = parents[i] == -1 ? "-" : g.sommet(parents[i]);

        bool ok = (inf ? a.distance == -1 : distances[i] == a.distance) && par == a.parent;
        toutBon = toutBon && ok;

        cout << "  " << a.sommet << " : " << dist << " / " << par << "   chemin : ";
        if (inf)
            cout << "(aucun)";
        else
            for (const string& x : g.extraireChemin(parents, a.sommet)) cout << x << ' ';
        cout << (ok ? "  OK" : "  ERREUR") << "\n";
    }
    cout << (toutBon ? "-> Tout est bon.\n\n" : "-> Il y a des erreurs.\n\n");
}

int main() {
    // graphe non orienté
    Graphe<string, int> g1;
    for (string s : {"A", "B", "C", "D", "E"}) g1.ajouterSommet(s);
    g1.ajouterAreteNonOrientee("A", "B", 4);
    g1.ajouterAreteNonOrientee("A", "C", 1);
    g1.ajouterAreteNonOrientee("C", "B", 2);
    g1.ajouterAreteNonOrientee("B", "D", 5);
    g1.ajouterAreteNonOrientee("C", "D", 8);
    g1.ajouterAreteNonOrientee("D", "E", 3);
    g1.ajouterAreteNonOrientee("C", "E", 12);
    tester("Exercice 1", g1, "A",
           {{"A", 0, "-"}, {"B", 3, "C"}, {"C", 1, "A"}, {"D", 8, "B"}, {"E", 11, "D"}});

    // graphe orienté
    Graphe<string, int> g2;
    for (string s : {"a", "b", "c", "d", "e", "f"}) g2.ajouterSommet(s);
    g2.ajouterArete("a", "b", 3);
    g2.ajouterArete("a", "c", 9);
    g2.ajouterArete("a", "f", 14);
    g2.ajouterArete("b", "c", 4);
    g2.ajouterArete("b", "d", 15);
    g2.ajouterArete("c", "d", 6);
    g2.ajouterArete("c", "f", 2);
    g2.ajouterArete("d", "e", 1);
    g2.ajouterArete("f", "e", 9);
    g2.ajouterArete("f", "d", 3);
    tester("Exercice 2", g2, "a",
           {{"a", 0, "-"}, {"b", 3, "a"}, {"c", 7, "b"}, {"d", 12, "f"}, {"e", 13, "d"},
            {"f", 9, "c"}});

    // orienté, arête de poids 0, sommet inatteignable
    Graphe<string, int> g3;
    for (string s : {"a", "b", "c", "d", "e", "f", "g", "h"}) g3.ajouterSommet(s);
    g3.ajouterArete("a", "b", 2);
    g3.ajouterArete("a", "c", 6);
    g3.ajouterArete("b", "c", 3);
    g3.ajouterArete("b", "d", 8);
    g3.ajouterArete("c", "d", 1);
    g3.ajouterArete("c", "e", 7);
    g3.ajouterArete("d", "e", 2);
    g3.ajouterArete("d", "f", 9);
    g3.ajouterArete("e", "f", 0);
    g3.ajouterArete("e", "g", 5);
    g3.ajouterArete("f", "g", 1);
    g3.ajouterArete("h", "a", 1);
    g3.ajouterArete("h", "g", 2);
    tester("Exercice 3", g3, "a",
           {{"a", 0, "-"}, {"b", 2, "a"}, {"c", 5, "b"}, {"d", 6, "c"}, {"e", 8, "d"},
            {"f", 8, "e"}, {"g", 9, "f"}, {"h", -1, "-"}});

    return 0;
}

#include <iostream>
#include <vector>
#include <string>
#include <queue>
#include <climits>
#include <iomanip>
#include <algorithm>

using namespace std;

const int INF = INT_MAX;

// Claude sugeriu usar enum ao inves de criar 3 dijkstra
enum Criterio { CUSTO, DISTANCIA, TEMPO };

struct Aresta {
    int destino;
    int custo;       // R$
    int distancia;   // km
    int tempo;       // minutos
};

int pesoDa(const Aresta& a, Criterio c) {
    if (c == CUSTO) return a.custo;
    if (c == DISTANCIA) return a.distancia;
    return a.tempo;
}

class GrafoPonderado {
public:
    int numVertices;
    vector<string> nomes;
    vector<vector<Aresta>> listaAdj;

    GrafoPonderado(int vertices) : numVertices(vertices) { // construtor
        listaAdj.resize(vertices);
        nomes.resize(vertices);
    }

    void adicionarAresta(int origem, int destino, int custo, int distancia, int tempo) {
        if (origem >= 0 && origem < numVertices && destino >= 0 && destino < numVertices) {
            listaAdj[origem].push_back({destino, custo, distancia, tempo});
            listaAdj[destino].push_back({origem, custo, distancia, tempo});
        } else {
            cout << "Erro: vertices invalidos" << endl;
        }
    }

    const Aresta* buscarAresta(int u, int v) const {
        for (const Aresta& a : listaAdj[u]) {
            if (a.destino == v) return &a;
        }
        return nullptr;
    }
};

struct Resultado {
    vector<int> dist;
    vector<int> anterior;
};

Resultado dijkstra(const GrafoPonderado& g, int origem, Criterio criterio) {
    vector<int> dist(g.numVertices, INF);
    vector<int> anterior(g.numVertices, -1);
    vector<bool> visitado(g.numVertices, false);

    // Min-heap
    priority_queue<pair<int,int>, vector<pair<int,int>>, greater<pair<int,int>>> pq;

    dist[origem] = 0;
    pq.push({0, origem});

    while (!pq.empty()) {
        int u = pq.top().second;
        pq.pop();

        if (visitado[u]) continue;
        visitado[u] = true;

        for (const Aresta& a : g.listaAdj[u]) {
            int v = a.destino;
            int peso = pesoDa(a, criterio); // retorna o valor q a gente quer de acordo com o criterio do enum e a aresta

            if (dist[u] != INF && dist[u] + peso < dist[v]) {
                dist[v] = dist[u] + peso;
                anterior[v] = u;
                pq.push({dist[v], v});
            }
        }
    }
    return {dist, anterior};
}

vector<int> reconstruirCaminho(const vector<int>& anterior, int destino) {
    vector<int> caminho;
    for (int v = destino; v != -1; v = anterior[v]) caminho.push_back(v);
    reverse(caminho.begin(), caminho.end());
    return caminho;
}

void mostrarCaminho(const GrafoPonderado& g, const string& titulo, const Resultado& r, int destino) {
    cout << "\n=== " << titulo << " ===\n";
    if (r.dist[destino] == INF) {
        cout << "Destino inacessivel\n";
        return;
    }
    vector<int> caminho = reconstruirCaminho(r.anterior, destino);

    int totalCusto = 0, totalDist = 0, totalTempo = 0;
    for (size_t i = 0; i < caminho.size(); i++) {
        cout << g.nomes[caminho[i]];
        if (i + 1 < caminho.size()) {
            cout << " -> ";
            const Aresta* a = g.buscarAresta(caminho[i], caminho[i + 1]);
            totalCusto += a->custo;
            totalDist  += a->distancia;
            totalTempo += a->tempo;
        }
    }
    cout << "\nCusto total:     R$ " << totalCusto
         << "\nDistancia total: " << totalDist << " km"
         << "\nTempo total:     " << totalTempo / 60 << "h" << setw(2) << setfill('0')
         << totalTempo % 60 << "min" << setfill(' ') << "\n";
}

vector<vector<int>> montarMatriz(const GrafoPonderado& g, Criterio c) {
    vector<vector<int>> m(g.numVertices, vector<int>(g.numVertices, INF));
    for (int i = 0; i < g.numVertices; i++) {
        m[i][i] = 0;
        for (const Aresta& a : g.listaAdj[i]) {
            m[i][a.destino] = pesoDa(a, c);
        }
    }
    return m;
}

void mostrarMatriz(const GrafoPonderado& g, const string& titulo, const vector<vector<int>>& m) {
    cout << "\n=== " << titulo << " ===\n"; // Claude ajudou a deixa o cout mais bonito
    cout << setw(16) << " ";
    for (int j = 0; j < g.numVertices; j++) cout << setw(16) << g.nomes[j];
    cout << "\n";
    for (int i = 0; i < g.numVertices; i++) {
        cout << setw(16) << g.nomes[i];
        for (int j = 0; j < g.numVertices; j++) {
            if (m[i][j] == INF) cout << setw(16) << "INF";
            else                cout << setw(16) << m[i][j];
        }
        cout << "\n";
    }
}
// representar a rota otimizada geral, minimizando o custo total de deslocamentos 
// necessários para conectar todos os destinos.
// Claude ajudou a resolver erros na função prim
void prim(const GrafoPonderado& g, int inicio, Criterio criterio) {
    vector<bool> naArvore(g.numVertices, false);
    vector<int> chave(g.numVertices, INF);
    vector<int> pai(g.numVertices, -1);
    priority_queue<pair<int,int>, vector<pair<int,int>>, greater<pair<int,int>>> pq;

    chave[inicio] = 0;
    pq.push({0, inicio});

    while (!pq.empty()) {
        int u = pq.top().second;
        pq.pop();
        if (naArvore[u]) continue;
        naArvore[u] = true;

        for (const Aresta& a : g.listaAdj[u]) {
            int peso = pesoDa(a, criterio);
            if (!naArvore[a.destino] && peso < chave[a.destino]) {
                chave[a.destino] = peso;
                pai[a.destino] = u;
                pq.push({peso, a.destino});
            }
        }
    }

    // claude ajudou a fazer esta parte principalmente
    cout << "\n=== ARVORE GERADORA MINIMA (Prim) ===\n";
    int totalCusto = 0, totalDist = 0, totalTempo = 0;
    for (int v = 0; v < g.numVertices; v++) {
        if (pai[v] == -1) continue;
        const Aresta* a = g.buscarAresta(pai[v], v);
        cout << g.nomes[pai[v]] << " - " << g.nomes[v]
             << " | R$ " << a->custo << " | " << a->distancia << " km | "
             << a->tempo / 60 << "h" << setw(2) << setfill('0') << a->tempo % 60
             << setfill(' ') << "min\n";
        totalCusto += a->custo;
        totalDist  += a->distancia;
        totalTempo += a->tempo;
    }
    cout << "Total da AGM -> Custo: R$ " << totalCusto
         << " | Distancia: " << totalDist << " km"
         << " | Tempo: " << totalTempo / 60 << "h" << totalTempo % 60 << "min\n";
}

void mostrarGrafo(const GrafoPonderado& g) {
    cout << "=== GRAFO ORIGINAL (lista de adjacencia) ===\n";
    for (int i = 0; i < g.numVertices; i++) {
        cout << g.nomes[i] << " (" << g.listaAdj[i].size() << " arestas):\n";
        for (const Aresta& a : g.listaAdj[i]) { // Claude ajudou a fazer esse cout bonito
            cout << "   -> " << g.nomes[a.destino]
                 << " | R$ " << a.custo
                 << " | " << a.distancia << " km"
                 << " | " << a.tempo / 60 << "h" << setw(2) << setfill('0') << a.tempo % 60
                 << setfill(' ') << "min\n";
        }
    }
}

int main() {
    GrafoPonderado g(8);
    g.nomes = {"Brasil", "Estados Unidos", "Reino Unido", "Franca",
               "Paises Baixos", "Eslovaquia", "Alemanha", "Italia"};
    
    // Exemplo pra mim nn precisar ir lá em cima checar
    // Origem, Destino, Custo, Distancia, Tempo
    // g.adicionarAresta(0, 1, 5500, 8170, 24 * 60);   // Brasil -> EUA
    g.adicionarAresta(0, 1, 5200, 9450, 12); // Brasil -> Reino Unido
    g.adicionarAresta(0, 2, 5500, 8170, 24); // Brasil -> Estados Unidos
    g.adicionarAresta(0, 3, 5100, 9400, 11.5); // Brasil -> França
    g.adicionarAresta(1, 0, 5200, 9450, 12); // Reino Unido -> Brasil
    g.adicionarAresta(1, 2, 3800, 5570, 8); // Reino Unido -> Estados Unidos
    g.adicionarAresta(1, 3, 1100, 500, 2); // Reino Unido -> França
    g.adicionarAresta(2, 0, 5500, 8170, 24); // Estados Unidos -> Brasil
    g.adicionarAresta(2, 1, 4800, 6030, 13); // Estados Unidos -> Reino Unido
    g.adicionarAresta(2, 3, 4200, 5840, 7.5); // Estados Unidos -> França
    g.adicionarAresta(3, 0, 5100, 9400, 11.5); // França -> Brasil
    g.adicionarAresta(3, 1, 1100, 500, 2); // França -> Reino Unido
    g.adicionarAresta(3, 2, 4200, 5840, 7.5); // França -> Estados Unidos
    g.adicionarAresta(3, 4, 920, 520, 3); // França -> Países Baixos
    g.adicionarAresta(3, 6, 850, 1350, 2.25); // França -> Eslováquia
    g.adicionarAresta(3, 7, 780, 1420, 2); // França -> Itália
    g.adicionarAresta(4, 3, 920, 520, 3); // Países Baixos -> França
    g.adicionarAresta(4, 5, 580, 650, 6); // Países Baixos -> Alemanha
    g.adicionarAresta(4, 6, 980, 985, 13); // Países Baixos -> Eslováquia
    g.adicionarAresta(5, 4, 580, 650, 6); // Alemanha -> Países Baixos
    g.adicionarAresta(5, 6, 450, 680, 7); // Alemanha -> Eslováquia
    g.adicionarAresta(5, 7, 1100, 1180, 2); // Alemanha -> Itália
    g.adicionarAresta(6, 3, 850, 1350, 2.25); // Eslováquia -> França
    g.adicionarAresta(6, 4, 980, 985, 13); // Eslováquia -> Países Baixos
    g.adicionarAresta(6, 5, 550, 660, 6); // Eslováquia -> Alemanha
    g.adicionarAresta(6, 7, 620, 1120, 1.75); // Eslováquia -> Itália
    g.adicionarAresta(7, 3, 780, 1420, 2); // Itália -> França
    g.adicionarAresta(7, 5, 1100, 1180, 2); // Itália -> Alemanha
    g.adicionarAresta(7, 6, 620, 1120, 1.75); // Itália -> Eslováquia

    int origem = 0;   // Brasil
    int destino = 7;  // Italia

    mostrarGrafo(g);

    mostrarMatriz(g, "MATRIZ DE CUSTO (R$)",     montarMatriz(g, CUSTO));
    mostrarMatriz(g, "MATRIZ DE DISTANCIA (km)", montarMatriz(g, DISTANCIA));
    mostrarMatriz(g, "MATRIZ DE TEMPO (min)",    montarMatriz(g, TEMPO));

    mostrarCaminho(g, "MENOR CAMINHO POR CUSTO",     dijkstra(g, origem, CUSTO),     destino);
    mostrarCaminho(g, "MENOR CAMINHO POR DISTANCIA", dijkstra(g, origem, DISTANCIA), destino);
    mostrarCaminho(g, "MENOR CAMINHO POR TEMPO",     dijkstra(g, origem, TEMPO),     destino);

    prim(g, origem, CUSTO);

    return 0;
}
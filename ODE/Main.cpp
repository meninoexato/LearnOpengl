#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include "stb_image.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/type_ptr.hpp>

#include "shaders.h"
#include "camera.h"

// ODE (Open Dynamics Engine)
#include <ode/ode.h>

#include <iostream>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>


// =====================================================================
// CONFIGURAÇÃO DO TESTE (mude aqui e recompile)
// =====================================================================
// false = chão é uma caixa (colisão trimesh x caixa)
// true  = chão é uma MALHA ESTÁTICA (trimesh sem corpo, 12 triângulos):
//         testa trimesh em movimento x trimesh estático -> "malha com malha"
constexpr bool kFloorAsStaticMesh = false;

// true = cria uma segunda peça (girada) caindo sobre a primeira:
//        testa trimesh x trimesh, as duas em movimento -> "malha com malha"
constexpr bool kSecondPart = true;

constexpr float kPartScale = 30.0f;     // a peça original tem ~0,17 m; com 30 fica com ~5 unidades
constexpr dReal kBoxMass = 1.0;         // massa de cada caixa da parede e do cubo
constexpr dReal kPartMass = 1.0;        // massa da peça (aproximada por uma caixa para a inércia)

// ---- Parâmetros próprios da ODE (não existem nas outras engines) ----
// true  = dWorldQuickStep (solver iterativo, o mesmo tipo de solver do Bullet e do Jolt)
// false = dWorldStep (solver exato, mais lento e preciso)
constexpr bool kUseQuickStep = true;
constexpr int kQuickStepIterations = 10;   // o Bullet usa 10 por padrão
// A ODE precisa de um limite de contatos por par de objetos (o Bullet e o Jolt gerenciam isso sozinhos).
constexpr int kMaxContactsPerPair = 8;


// =====================================================================
// TESTE DO FURO (tecla ESPAÇO)
// Solta um cubinho alinhado com o eixo de um furo da peça. Se a colisão fosse
// uma caixa em volta da peça, o cubo ficaria em cima; com a malha real ele
// atravessa o furo. Posições dos 8 furos passantes, no sistema LOCAL da peça
// (já escalada e centralizada), medidas direto da malha: { x, z }.
// =====================================================================
constexpr int kHoleCount = 8;
const float kHoleXZ[kHoleCount][2] = {
	{ 0.686f, -0.595f}, {-1.004f,  0.195f}, { 2.156f,  0.355f}, {-0.224f,  1.895f},
	{-2.254f, -1.905f}, { 2.306f, -1.445f}, {-2.254f,  0.945f}, { 1.476f,  1.105f}
};
constexpr float kHoleRadius = 0.155f;   // raio dos furos
constexpr float kDropHalf = 0.075f;     // meia-aresta do cubo (cabe no furo com folga)
constexpr float kDropHeight = 2.5f;     // distância acima da face da peça onde o cubo nasce
constexpr float kDropSpeed = 6.0f;      // velocidade inicial na direção do furo
bool gDropRequested = false;            // ligado pela tecla ESPAÇO


// =====================================================================
// Modos de visualização (alternados pelo teclado)
//   B = alterna entre MALHA (visual) e CORPO DE COLISÃO (ODE)
//   O = liga/desliga a SOBREPOSIÇÃO (mostra os dois ao mesmo tempo)
// =====================================================================
bool gCollisionView = false;   // false = malha visual, true = corpo de colisão
bool gOverlay = false;         // true = desenha os dois juntos

static void OnViewModeChanged(GLFWwindow* window);


// =====================================================================
// MEDIÇÃO DO TEMPO DE FÍSICA (bloco IDÊNTICO nos três programas: Jolt, Bullet e ODE)
// =====================================================================
// Para a comparação ser justa, os programas:
//   - usam o mesmo passo fixo (60 Hz) com acumulador e o mesmo limite de 0,1 s por frame;
//   - cronometram CADA passo de física separadamente (só a chamada da física, sem desenho);
//   - usam o mesmo relógio (steady_clock) e o mesmo relatório (a cada 1 s + resumo final);
//   - contam o tempo a partir do início do laço de render (não conta o carregamento);
//   - não usam interpolação de movimento no desenho (o desenho mostra o último passo).
// Durante a medição: NÃO aperte ESPAÇO (cria corpos novos) e deixe a janela em foco.
constexpr float kPhysicsStep = 1.0f / 60.0f;
constexpr float kMaxFrameTime = 0.1f;
constexpr float kWarmupSeconds = 1.0f;      // o resumo mostra também os números SEM este tempo inicial
constexpr float kAutoCloseSeconds = 10.0f;   // > 0: fecha sozinho após esse tempo e mostra o resumo (0 = só ESC)

struct PhysicsTimer
{
	using Clock = std::chrono::steady_clock;

	std::vector<double> allSteps;        // todos os passos (ms)
	std::vector<double> afterWarmup;     // passos depois do aquecimento (ms)

	// acumuladores do relatório de 1 segundo
	double secSum = 0.0, secWorst = 0.0;
	int secSteps = 0, secFrames = 0;
	float lastReport = 0.0f;

	// chame com a duração (ms) de CADA passo de física; 'now' = segundos desde o início do laço
	void AddStep(double ms, float now)
	{
		secSum += ms;
		secWorst = std::max(secWorst, ms);
		++secSteps;
		allSteps.push_back(ms);
		if (now >= kWarmupSeconds)
			afterWarmup.push_back(ms);
	}

	// chame uma vez por frame, depois dos passos de física
	void EndFrame(float now)
	{
		++secFrames;
		if (now - lastReport >= 1.0f)
		{
			std::cout << "Fisica: " << (secSteps ? secSum / secSteps : 0.0) << " ms/passo (media)"
				<< " | pior passo " << secWorst << " ms"
				<< " | " << secSteps << " passos em " << secFrames << " frames"
				<< " | " << secSum / secFrames << " ms/frame" << std::endl;

			secSum = 0.0;
			secWorst = 0.0;
			secSteps = 0;
			secFrames = 0;
			lastReport = now;
		}
	}

	static void PrintLine(const char* title, std::vector<double> v)
	{
		if (v.empty())
			return;
		std::sort(v.begin(), v.end());
		double sum = 0.0;
		for (double x : v)
			sum += x;
		auto pct = [&](double p) { return v[(size_t)(p * (double)(v.size() - 1))]; };

		std::cout << "  " << title << ": " << v.size() << " passos | media " << sum / v.size()
			<< " ms | mediana " << pct(0.5) << " | p95 " << pct(0.95)
			<< " | p99 " << pct(0.99) << " | pior " << v.back() << " ms" << std::endl;
	}

	void PrintSummary(const char* engine) const
	{
		std::cout << "\n=== RESUMO DA FISICA: " << engine << " (passo fixo de "
			<< kPhysicsStep * 1000.0f << " ms) ===" << std::endl;
		PrintLine("Tudo            ", allSteps);
		if (kWarmupSeconds > 0.0f)
			PrintLine("Apos aquecimento", afterWarmup);
	}
};


// Forward declarations
void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void mouse_callback(GLFWwindow* window, double xpos, double ypos);
void scroll_callback(GLFWwindow* window, double xoffset, double yoffset);
void processInput(GLFWwindow* window);


// Window settings
const unsigned int SCR_WIDTH = 800;
const unsigned int SCR_HEIGHT = 600;


// Camera (afastada para enxergar a peça e a parede)
Camera camera(glm::vec3(0.0f, 6.0f, 20.0f));
float lastX = SCR_WIDTH / 2.0f;
float lastY = SCR_HEIGHT / 2.0f;
bool firstMouse = true;


// Timing
float deltaTime = 0.0f;
float lastFrame = 0.0f;


// =====================================================================
// Malha de triângulos compartilhada entre OpenGL e ODE
// =====================================================================
// A MESMA geometria alimenta o desenho (OpenGL) e a colisão (ODE).
struct MeshData
{
	std::vector<float> vertices;        // 5 floats por vértice: x y z u v
	std::vector<unsigned int> indices;  // 3 índices por triângulo
};

// Carrega o arquivo .mesh exportado do hier.lnc.
// Formato: uint32 nVerts, uint32 nIndices, float[nVerts*5] (x y z u v), uint32[nIndices]
static bool LoadMeshFile(const char* path, MeshData& out, float scale)
{
	std::ifstream f(path, std::ios::binary);
	if (!f)
		return false;

	uint32_t nV = 0, nI = 0;
	f.read(reinterpret_cast<char*>(&nV), 4);
	f.read(reinterpret_cast<char*>(&nI), 4);
	if (!f)
		return false;

	out.vertices.resize((size_t)nV * 5);
	out.indices.resize(nI);

	f.read(reinterpret_cast<char*>(out.vertices.data()),
		(std::streamsize)(out.vertices.size() * sizeof(float)));
	f.read(reinterpret_cast<char*>(out.indices.data()),
		(std::streamsize)(out.indices.size() * sizeof(uint32_t)));
	if (!f)
		return false;

	// aplica a escala em x y z (u v ficam como estão)
	for (size_t i = 0; i < out.vertices.size(); i += 5)
	{
		out.vertices[i] *= scale;
		out.vertices[i + 1] *= scale;
		out.vertices[i + 2] *= scale;
	}
	return true;
}

// Tenta abrir o .mesh em alguns lugares comuns
static bool LoadMeshFromKnownPaths(const char* fileName, MeshData& out, float scale)
{
	const char* folders[] = { "../textura/", "textura/", "", "../" };
	for (const char* folder : folders)
	{
		std::string path = std::string(folder) + fileName;
		if (LoadMeshFile(path.c_str(), out, scale))
		{
			std::cout << "Malha carregada: " << path << std::endl;
			return true;
		}
	}
	return false;
}

// Move a malha para que o centro da caixa envolvente fique na origem.
// Na ODE, a origem do corpo é o centro de massa assumido; peças de CAD costumam
// ter a origem deslocada, o que faria a peça girar de forma estranha.
// Devolve as dimensões (largura, altura, profundidade) da malha.
static glm::vec3 CenterMeshAtOrigin(MeshData& mesh)
{
	glm::vec3 mn(1e30f), mx(-1e30f);
	for (size_t i = 0; i + 4 < mesh.vertices.size(); i += 5)
	{
		glm::vec3 p(mesh.vertices[i], mesh.vertices[i + 1], mesh.vertices[i + 2]);
		mn = glm::min(mn, p);
		mx = glm::max(mx, p);
	}

	glm::vec3 center = (mn + mx) * 0.5f;
	for (size_t i = 0; i + 4 < mesh.vertices.size(); i += 5)
	{
		mesh.vertices[i] -= center.x;
		mesh.vertices[i + 1] -= center.y;
		mesh.vertices[i + 2] -= center.z;
	}
	return mx - mn;
}


// =====================================================================
// ODE: mundo, armazenamento e criação de corpos
// =====================================================================
dWorldID gWorld = nullptr;
dSpaceID gSpace = nullptr;
dJointGroupID gContactGroup = nullptr;
dBodyID gCubeBody = nullptr;     // usado no callback (só o cubo "quica", como nas outras engines)

// A ODE NÃO copia os dados do trimesh: os vetores abaixo precisam continuar vivos
// enquanto o trimesh existir.
struct OdeMeshStorage
{
	std::vector<float> positions;      // 3 floats por vértice
	std::vector<dTriIndex> indices;    // 3 por triângulo
	dTriMeshDataID data = nullptr;
};

// Guarda o que precisa ser apagado à mão no final (os corpos e as geometrias
// são apagados quando o mundo e o espaço são destruídos).
struct PhysicsStore
{
	std::vector<OdeMeshStorage*> meshStorages;
};

// Chamada pela ODE para cada par de geometrias que PODE colidir: gera os contatos.
static void NearCallback(void* /*data*/, dGeomID o1, dGeomID o2)
{
	dBodyID b1 = dGeomGetBody(o1);
	dBodyID b2 = dGeomGetBody(o2);

	// dois objetos estáticos nunca colidem
	if (!b1 && !b2)
		return;
	// corpos ligados por uma junta não colidem entre si
	if (b1 && b2 && dAreConnectedExcluding(b1, b2, dJointTypeContact))
		return;

	dContact contact[kMaxContactsPerPair];
	const bool cubeInvolved = (b1 == gCubeBody || b2 == gCubeBody);
	for (int i = 0; i < kMaxContactsPerPair; ++i)
	{
		contact[i].surface.mode = dContactSoftCFM | (cubeInvolved ? dContactBounce : 0);
		contact[i].surface.mu = 0.5;           // atrito
		contact[i].surface.bounce = 0.1;       // restituição (só quando o cubo participa)
		contact[i].surface.bounce_vel = 0.1;
		contact[i].surface.soft_cfm = 1e-5;
	}

	const int n = dCollide(o1, o2, kMaxContactsPerPair, &contact[0].geom, sizeof(dContact));
	for (int i = 0; i < n; ++i)
	{
		dJointID c = dJointCreateContact(gWorld, gContactGroup, &contact[i]);
		dJointAttach(c, b1, b2);
	}
}

// Caixa dinâmica simples (convexa). Tamanhos = arestas completas (não meias-arestas).
static dBodyID AddBox(dReal lx, dReal ly, dReal lz, dReal mass, const glm::vec3& position)
{
	dBodyID body = dBodyCreate(gWorld);

	dMass m;
	dMassSetBox(&m, 1.0, lx, ly, lz);
	dMassAdjust(&m, mass);
	dBodySetMass(body, &m);

	dGeomID geom = dCreateBox(gSpace, lx, ly, lz);
	dGeomSetBody(geom, body);

	dBodySetPosition(body, position.x, position.y, position.z);
	return body;
}

// Cria os dados de um trimesh a partir de posições e índices (sem copiar: guarda no storage)
static OdeMeshStorage* CreateTriMeshData(PhysicsStore& store,
	const std::vector<float>& positions, const std::vector<dTriIndex>& indices)
{
	OdeMeshStorage* storage = new OdeMeshStorage();
	storage->positions = positions;
	storage->indices = indices;

	storage->data = dGeomTriMeshDataCreate();
	dGeomTriMeshDataBuildSingle(
		storage->data,
		storage->positions.data(), 3 * (int)sizeof(float), (int)(storage->positions.size() / 3),
		storage->indices.data(), (int)storage->indices.size(), 3 * (int)sizeof(dTriIndex));

	store.meshStorages.push_back(storage);
	return storage;
}

// Peça complexa como MALHA DINÂMICA (trimesh ligado a um corpo)
static dBodyID AddTriMeshPart(PhysicsStore& store, const MeshData& mesh, const glm::vec3& extents,
	dReal mass, const glm::vec3& position, float angleZ)
{
	// copia as posições (descarta u v) e os índices
	std::vector<float> positions;
	for (size_t i = 0; i + 4 < mesh.vertices.size(); i += 5)
	{
		positions.push_back(mesh.vertices[i]);
		positions.push_back(mesh.vertices[i + 1]);
		positions.push_back(mesh.vertices[i + 2]);
	}
	std::vector<dTriIndex> indices;
	for (unsigned int idx : mesh.indices)
		indices.push_back((dTriIndex)idx);

	OdeMeshStorage* storage = CreateTriMeshData(store, positions, indices);

	dGeomID geom = dCreateTriMesh(gSpace, storage->data, nullptr, nullptr, nullptr);
	dBodyID body = dBodyCreate(gWorld);

	// Inércia: aproximada por uma caixa com as dimensões reais da malha
	// (mesma ideia dos testes da Jolt e do Bullet, para a comparação ser justa).
	dMass m;
	dMassSetBox(&m, 1.0, extents.x, extents.y, extents.z);
	dMassAdjust(&m, mass);
	dBodySetMass(body, &m);

	dGeomSetBody(geom, body);
	dBodySetPosition(body, position.x, position.y, position.z);

	if (angleZ != 0.0f)
	{
		dMatrix3 R;
		dRFromAxisAndAngle(R, 0, 0, 1, angleZ);
		dBodySetRotation(body, R);
	}
	return body;
}

// Chão como MALHA ESTÁTICA: caixa feita de 12 triângulos, trimesh SEM corpo
static dGeomID CreateStaticBoxMesh(PhysicsStore& store, float hx, float hy, float hz)
{
	const std::vector<float> v = {
		-hx, -hy, -hz,   hx, -hy, -hz,   hx,  hy, -hz,  -hx,  hy, -hz,
		-hx, -hy,  hz,   hx, -hy,  hz,   hx,  hy,  hz,  -hx,  hy,  hz
	};
	const std::vector<dTriIndex> tris = {
		0,2,1, 0,3,2,   // face -z
		4,5,6, 4,6,7,   // face +z
		0,1,5, 0,5,4,   // face -y
		3,7,6, 3,6,2,   // face +y
		0,4,7, 0,7,3,   // face -x
		1,2,6, 1,6,5    // face +x
	};

	OdeMeshStorage* storage = CreateTriMeshData(store, v, tris);
	return dCreateTriMesh(gSpace, storage->data, nullptr, nullptr, nullptr);
}

// Monta a matriz de modelo do OpenGL a partir da posição E rotação de um corpo da ODE
static glm::mat4 BodyModel(dBodyID body)
{
	const dReal* pos = dBodyGetPosition(body);
	const dReal* rot = dBodyGetRotation(body);   // matriz 3x4, por linhas

	glm::mat4 model(1.0f);
	model[0][0] = (float)rot[0]; model[1][0] = (float)rot[1]; model[2][0] = (float)rot[2];
	model[0][1] = (float)rot[4]; model[1][1] = (float)rot[5]; model[2][1] = (float)rot[6];
	model[0][2] = (float)rot[8]; model[1][2] = (float)rot[9]; model[2][2] = (float)rot[10];

	model[3][0] = (float)pos[0];
	model[3][1] = (float)pos[1];
	model[3][2] = (float)pos[2];
	return model;
}


// =====================================================================
// Shader simples de cor sólida, para desenhar o corpo de colisão
// (fica dentro deste arquivo: não depende dos seus arquivos .glsl)
// =====================================================================
static GLuint CompileGLShader(GLenum type, const char* source)
{
	GLuint shader = glCreateShader(type);
	glShaderSource(shader, 1, &source, nullptr);
	glCompileShader(shader);

	GLint ok = 0;
	glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
	if (!ok)
	{
		char log[1024];
		glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
		std::cout << "Erro ao compilar shader de colisao: " << log << std::endl;
	}
	return shader;
}

static GLuint CreateFlatColorProgram()
{
	const char* vs =
		"#version 330 core\n"
		"layout (location = 0) in vec3 aPos;\n"
		"uniform mat4 model;\n"
		"uniform mat4 view;\n"
		"uniform mat4 projection;\n"
		"void main() { gl_Position = projection * view * model * vec4(aPos, 1.0); }\n";

	const char* fs =
		"#version 330 core\n"
		"out vec4 FragColor;\n"
		"uniform vec3 color;\n"
		"void main() { FragColor = vec4(color, 1.0); }\n";

	GLuint v = CompileGLShader(GL_VERTEX_SHADER, vs);
	GLuint f = CompileGLShader(GL_FRAGMENT_SHADER, fs);

	GLuint program = glCreateProgram();
	glAttachShader(program, v);
	glAttachShader(program, f);
	glLinkProgram(program);

	GLint ok = 0;
	glGetProgramiv(program, GL_LINK_STATUS, &ok);
	if (!ok)
	{
		char log[1024];
		glGetProgramInfoLog(program, sizeof(log), nullptr, log);
		std::cout << "Erro ao linkar shader de colisao: " << log << std::endl;
	}

	glDeleteShader(v);
	glDeleteShader(f);
	return program;
}


int main()
{
	// Initialize GLFW
	if (!glfwInit())
	{
		std::cout << "Failed to initialize GLFW\n";
		return -1;
	}

	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

#ifdef __APPLE__
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

	GLFWwindow* window = glfwCreateWindow(
		SCR_WIDTH, SCR_HEIGHT, "LearnOpenGL - ODE (trimesh)", nullptr, nullptr);

	if (window == nullptr)
	{
		std::cout << "Failed to create GLFW window\n";
		glfwTerminate();
		return -1;
	}

	glfwMakeContextCurrent(window);
	glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
	glfwSetCursorPosCallback(window, mouse_callback);
	glfwSetScrollCallback(window, scroll_callback);
	glfwSetInputMode(window, GLFW_CURSOR, GLFW_CURSOR_DISABLED);

	// Load OpenGL functions
	if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
	{
		std::cout << "Failed to initialize GLAD\n";
		glfwDestroyWindow(window);
		glfwTerminate();
		return -1;
	}

	glEnable(GL_DEPTH_TEST);

	// ---------------------------------------------------------
	// ODE initialization
	// ---------------------------------------------------------
	dInitODE2(0);
	dAllocateODEDataForThread(dAllocateMaskAll);   // inofensivo na thread principal

	gWorld = dWorldCreate();
	gSpace = dHashSpaceCreate(0);
	gContactGroup = dJointGroupCreate(0);

	dWorldSetGravity(gWorld, 0.0, -9.81, 0.0);
	dWorldSetQuickStepNumIterations(gWorld, kQuickStepIterations);
	dWorldSetContactSurfaceLayer(gWorld, 0.001);   // pequena tolerância de penetração (reduz tremor)

	// "Sleeping" (a ODE chama de auto-disable; vem DESLIGADO por padrão, aqui ligamos
	// para se comportar como o Jolt e o Bullet). Vale para os corpos criados DEPOIS desta linha.
	dWorldSetAutoDisableFlag(gWorld, 1);
	dWorldSetAutoDisableLinearThreshold(gWorld, 0.05);
	dWorldSetAutoDisableAngularThreshold(gWorld, 0.05);
	dWorldSetAutoDisableSteps(gWorld, 10);
	dWorldSetAutoDisableTime(gWorld, 0.5);

#ifdef dDOUBLE
	std::cout << "ODE: precisao dupla | ";
#else
	std::cout << "ODE: precisao simples | ";
#endif
	std::cout << (kUseQuickStep ? "dWorldQuickStep" : "dWorldStep")
		<< " (" << kQuickStepIterations << " iteracoes) | ate " << kMaxContactsPerPair
		<< " contatos por par | 1 thread" << std::endl;

	PhysicsStore store;

	// ---------------------------------------------------------
	// Create physics objects
	// ---------------------------------------------------------

	// CHÃO: estático (geometria SEM corpo). Caixa convexa OU malha estática.
	{
		dGeomID floorGeom = nullptr;
		if (kFloorAsStaticMesh)
		{
			floorGeom = CreateStaticBoxMesh(store, 10.0f, 0.25f, 10.0f);
			std::cout << "Chao: MALHA ESTATICA (trimesh sem corpo)" << std::endl;
		}
		else
		{
			floorGeom = dCreateBox(gSpace, 20.0, 0.5, 20.0);   // arestas completas
			std::cout << "Chao: caixa (dCreateBox)" << std::endl;
		}
		dGeomSetPosition(floorGeom, 0.0, -0.25, 0.0);
	}

	// CUBO: dinâmico (movido para o lado, para não nascer dentro da parede)
	gCubeBody = AddBox(1.0, 1.0, 1.0, kBoxMass, glm::vec3(8.0f, 5.0f, 0.0f));
	dBodyID cubeBody = gCubeBody;

	// PAREDE DE CAIXAS (dinâmicas), como no DynamicMeshTest da Jolt
	std::vector<dBodyID> wallBodies;
	for (int i = 0; i < 7; ++i)
		for (int j = i / 2; j < 7 - (i + 1) / 2; ++j)
		{
			glm::vec3 position(
				-3.5f + j * 1.0f + ((i & 1) ? 0.5f : 0.0f),
				0.5f + i * 1.0f,
				0.0f);

			wallBodies.push_back(AddBox(1.0, 1.0, 1.0, kBoxMass, position));
		}

	// PEÇA COMPLEXA COMO MALHA DINÂMICA (hier_part0.mesh, exportada do hier.lnc)
	MeshData part;
	if (!LoadMeshFromKnownPaths("hier_part0.mesh", part, kPartScale))
	{
		std::cout << "Nao encontrou hier_part0.mesh (procurei em ../textura/, textura/, ./ e ../)" << std::endl;
		glfwTerminate();
		return -1;
	}

	const glm::vec3 partExtents = CenterMeshAtOrigin(part);
	std::cout << "Vertices: " << part.vertices.size() / 5
		<< "  Triangulos: " << part.indices.size() / 3 << std::endl;

	std::vector<dBodyID> partBodies;

	auto tBuild0 = std::chrono::high_resolution_clock::now();

	partBodies.push_back(AddTriMeshPart(store, part, partExtents, kPartMass,
		glm::vec3(0.0f, 10.0f, 0.0f), 0.0f));

	if (kSecondPart)
	{
		// segunda peça, girada 90 graus em Z, caindo sobre a primeira (trimesh x trimesh)
		partBodies.push_back(AddTriMeshPart(store, part, partExtents, kPartMass,
			glm::vec3(1.0f, 18.0f, 1.0f), 1.57079632679f));
		std::cout << "Segunda peca criada (teste trimesh x trimesh)" << std::endl;
	}

	auto tBuild1 = std::chrono::high_resolution_clock::now();
	std::cout << "Tempo para criar as formas trimesh: "
		<< std::chrono::duration<double, std::milli>(tBuild1 - tBuild0).count() << " ms" << std::endl;

	// lista dos cubinhos do teste do furo
	std::vector<dBodyID> dropBodies;
	int nextHole = 0;

	// ---------------------------------------------------------
	// OpenGL shader
	// ---------------------------------------------------------
	Shader ourShader("Vcolor.glsl", "Fcolor.glsl");

	// shader de cor sólida para o modo de colisão
	GLuint flatProgram = CreateFlatColorProgram();
	const GLint flatModelLoc = glGetUniformLocation(flatProgram, "model");
	const GLint flatViewLoc = glGetUniformLocation(flatProgram, "view");
	const GLint flatProjLoc = glGetUniformLocation(flatProgram, "projection");
	const GLint flatColorLoc = glGetUniformLocation(flatProgram, "color");

	// Unit cube: position (x, y, z) and texture coordinates (u, v).
	float vertices[] = {
		 -0.5f,-0.5f,-0.5f, 0.0f,0.0f,  0.5f,-0.5f,-0.5f, 1.0f,0.0f,
		  0.5f, 0.5f,-0.5f, 1.0f,1.0f,  0.5f, 0.5f,-0.5f, 1.0f,1.0f,
		 -0.5f, 0.5f,-0.5f, 0.0f,1.0f, -0.5f,-0.5f,-0.5f, 0.0f,0.0f,

		 -0.5f,-0.5f, 0.5f, 0.0f,0.0f,  0.5f,-0.5f, 0.5f, 1.0f,0.0f,
		  0.5f, 0.5f, 0.5f, 1.0f,1.0f,  0.5f, 0.5f, 0.5f, 1.0f,1.0f,
		 -0.5f, 0.5f, 0.5f, 0.0f,1.0f, -0.5f,-0.5f, 0.5f, 0.0f,0.0f,

		 -0.5f, 0.5f, 0.5f, 1.0f,0.0f, -0.5f, 0.5f,-0.5f, 1.0f,1.0f,
		 -0.5f,-0.5f,-0.5f, 0.0f,1.0f, -0.5f,-0.5f,-0.5f, 0.0f,1.0f,
		 -0.5f,-0.5f, 0.5f, 0.0f,0.0f, -0.5f, 0.5f, 0.5f, 1.0f,0.0f,

		  0.5f, 0.5f, 0.5f, 1.0f,0.0f,  0.5f, 0.5f,-0.5f, 1.0f,1.0f,
		  0.5f,-0.5f,-0.5f, 0.0f,1.0f,  0.5f,-0.5f,-0.5f, 0.0f,1.0f,
		  0.5f,-0.5f, 0.5f, 0.0f,0.0f,  0.5f, 0.5f, 0.5f, 1.0f,0.0f,

		 -0.5f,-0.5f,-0.5f, 0.0f,1.0f,  0.5f,-0.5f,-0.5f, 1.0f,1.0f,
		  0.5f,-0.5f, 0.5f, 1.0f,0.0f,  0.5f,-0.5f, 0.5f, 1.0f,0.0f,
		 -0.5f,-0.5f, 0.5f, 0.0f,0.0f, -0.5f,-0.5f,-0.5f, 0.0f,1.0f,

		 -0.5f, 0.5f,-0.5f, 0.0f,1.0f,  0.5f, 0.5f,-0.5f, 1.0f,1.0f,
		  0.5f, 0.5f, 0.5f, 1.0f,0.0f,  0.5f, 0.5f, 0.5f, 1.0f,0.0f,
		 -0.5f, 0.5f, 0.5f, 0.0f,0.0f, -0.5f, 0.5f,-0.5f, 0.0f,1.0f
	};

	unsigned int VBO, VAO;
	glGenVertexArrays(1, &VAO);
	glGenBuffers(1, &VBO);

	glBindVertexArray(VAO);
	glBindBuffer(GL_ARRAY_BUFFER, VBO);
	glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);

	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE,
		5 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);

	glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE,
		5 * sizeof(float), (void*)(3 * sizeof(float)));
	glEnableVertexAttribArray(1);

	// caixa só com as 12 arestas (GL_LINES), para desenhar as caixas de colisão
	float lineCube[] = {
		// base (y = -0.5)
		-0.5f,-0.5f,-0.5f,   0.5f,-0.5f,-0.5f,
		 0.5f,-0.5f,-0.5f,   0.5f,-0.5f, 0.5f,
		 0.5f,-0.5f, 0.5f,  -0.5f,-0.5f, 0.5f,
		-0.5f,-0.5f, 0.5f,  -0.5f,-0.5f,-0.5f,
		// topo (y = +0.5)
		-0.5f, 0.5f,-0.5f,   0.5f, 0.5f,-0.5f,
		 0.5f, 0.5f,-0.5f,   0.5f, 0.5f, 0.5f,
		 0.5f, 0.5f, 0.5f,  -0.5f, 0.5f, 0.5f,
		-0.5f, 0.5f, 0.5f,  -0.5f, 0.5f,-0.5f,
		// arestas verticais
		-0.5f,-0.5f,-0.5f,  -0.5f, 0.5f,-0.5f,
		 0.5f,-0.5f,-0.5f,   0.5f, 0.5f,-0.5f,
		 0.5f,-0.5f, 0.5f,   0.5f, 0.5f, 0.5f,
		-0.5f,-0.5f, 0.5f,  -0.5f, 0.5f, 0.5f
	};

	unsigned int lineCubeVAO, lineCubeVBO;
	glGenVertexArrays(1, &lineCubeVAO);
	glGenBuffers(1, &lineCubeVBO);
	glBindVertexArray(lineCubeVAO);
	glBindBuffer(GL_ARRAY_BUFFER, lineCubeVBO);
	glBufferData(GL_ARRAY_BUFFER, sizeof(lineCube), lineCube, GL_STATIC_DRAW);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 3 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);
	glBindVertexArray(0);

	// VAO/VBO/EBO da peça (mesmo layout: posição + coordenada de textura)
	unsigned int partVAO, partVBO, partEBO;
	glGenVertexArrays(1, &partVAO);
	glGenBuffers(1, &partVBO);
	glGenBuffers(1, &partEBO);

	glBindVertexArray(partVAO);

	glBindBuffer(GL_ARRAY_BUFFER, partVBO);
	glBufferData(GL_ARRAY_BUFFER,
		part.vertices.size() * sizeof(float),
		part.vertices.data(), GL_STATIC_DRAW);

	// o EBO precisa ser ligado enquanto o VAO da peça está ativo
	glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, partEBO);
	glBufferData(GL_ELEMENT_ARRAY_BUFFER,
		part.indices.size() * sizeof(unsigned int),
		part.indices.data(), GL_STATIC_DRAW);

	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)0);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, 5 * sizeof(float), (void*)(3 * sizeof(float)));
	glEnableVertexAttribArray(1);

	glBindVertexArray(0);

	// ---------------------------------------------------------
	// Load textures
	// ---------------------------------------------------------
	unsigned int texture1, texture2;
	int width, height, nrChannels;

	stbi_set_flip_vertically_on_load(true);

	glGenTextures(1, &texture1);
	glBindTexture(GL_TEXTURE_2D, texture1);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

	unsigned char* data =
		stbi_load("../textura/container.jpg", &width, &height, &nrChannels, 0);

	if (data)
	{
		glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB,
			width, height, 0, GL_RGB, GL_UNSIGNED_BYTE, data);
		glGenerateMipmap(GL_TEXTURE_2D);
	}
	else
	{
		std::cout << "Failed to load container.jpg\n";
	}
	stbi_image_free(data);

	glGenTextures(1, &texture2);
	glBindTexture(GL_TEXTURE_2D, texture2);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);

	data = stbi_load("../textura/awesomeface.png",
		&width, &height, &nrChannels, STBI_rgb_alpha);

	if (data)
	{
		glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA,
			width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
		glGenerateMipmap(GL_TEXTURE_2D);
	}
	else
	{
		std::cout << "Failed to load awesomeface.png\n";
	}
	stbi_image_free(data);

	ourShader.use();
	ourShader.setInt("texture1", 0);
	ourShader.setInt("texture2", 1);


	// passo fixo de física (60 Hz) com acumulador + medição (ver PhysicsTimer),
	// exatamente como nos testes da Jolt e do Bullet
	float physicsAccumulator = 0.0f;
	PhysicsTimer physicsTimer;

	// mostra a legenda do modo inicial
	OnViewModeChanged(window);


	// o tempo da medição começa AQUI (o carregamento e a criação das formas não contam)
	lastFrame = static_cast<float>(glfwGetTime());
	const float loopStart = lastFrame;

	// ---------------------------------------------------------
	// Render loop
	// ---------------------------------------------------------
	while (!glfwWindowShouldClose(window))
	{
		const float currentFrame = static_cast<float>(glfwGetTime());
		deltaTime = currentFrame - lastFrame;
		lastFrame = currentFrame;

		// ESPAÇO -> solta um cubo sobre um furo da peça (alinhado com o eixo do furo)
		if (gDropRequested)
		{
			gDropRequested = false;

			dBodyID target = partBodies[0];
			const glm::mat4 pm = BodyModel(target);

			// lado da peça que está mais para cima no mundo (o furo é passante nos dois sentidos)
			const float sign = (pm * glm::vec4(0.0f, 1.0f, 0.0f, 0.0f)).y >= 0.0f ? 1.0f : -1.0f;

			const float* h = kHoleXZ[nextHole];
			nextHole = (nextHole + 1) % kHoleCount;

			const glm::vec3 localSpawn(h[0], sign * (partExtents.y * 0.5f + kDropHeight), h[1]);
			const glm::vec3 worldSpawn = glm::vec3(pm * glm::vec4(localSpawn, 1.0f));
			const glm::vec3 dir = glm::normalize(glm::vec3(pm * glm::vec4(0.0f, -sign, 0.0f, 0.0f)));

			// mesma rotação da peça: o cubo desce alinhado com o furo
			dQuaternion q;
			dBodyCopyQuaternion(target, q);

			const dReal edge = 2.0 * kDropHalf;
			dBodyID c = AddBox(edge, edge, edge, 0.2, worldSpawn);
			dBodySetQuaternion(c, q);
			dBodySetLinearVel(c, dir.x * kDropSpeed, dir.y * kDropSpeed, dir.z * kDropSpeed);
			dropBodies.push_back(c);

			std::cout << "Cubo solto sobre o furo " << (nextHole + kHoleCount - 1) % kHoleCount + 1
				<< " de " << kHoleCount << " (raio do furo " << kHoleRadius
				<< ", cubo de " << kDropHalf * 2.0f << ")" << std::endl;
		}

		const float simTime = currentFrame - loopStart;   // segundos desde o início do laço

		// Passo fixo com acumulador, igual aos testes da Jolt e do Bullet.
		// Um "passo" da ODE = detectar colisões + resolver + limpar os contatos.
		physicsAccumulator += std::min(deltaTime, kMaxFrameTime);
		while (physicsAccumulator >= kPhysicsStep)
		{
			const auto p0 = PhysicsTimer::Clock::now();

			dSpaceCollide(gSpace, nullptr, &NearCallback);
			if (kUseQuickStep)
				dWorldQuickStep(gWorld, kPhysicsStep);
			else
				dWorldStep(gWorld, kPhysicsStep);
			dJointGroupEmpty(gContactGroup);

			const auto p1 = PhysicsTimer::Clock::now();

			physicsTimer.AddStep(std::chrono::duration<double, std::milli>(p1 - p0).count(), simTime);
			physicsAccumulator -= kPhysicsStep;
		}
		physicsTimer.EndFrame(simTime);

		processInput(window);

		// fecha sozinho depois de kAutoCloseSeconds (para medições repetíveis)
		if (kAutoCloseSeconds > 0.0f && simTime >= kAutoCloseSeconds)
			glfwSetWindowShouldClose(window, true);

		// o que desenhar neste frame
		const bool drawMesh = !gCollisionView || gOverlay;
		const bool drawCollision = gCollisionView || gOverlay;

		// no modo só-colisão o fundo escurece para destacar as linhas
		if (gCollisionView && !gOverlay)
			glClearColor(0.04f, 0.05f, 0.08f, 1.0f);
		else
			glClearColor(0.2f, 0.3f, 0.3f, 1.0f);
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

		glm::mat4 projection = glm::perspective(
			glm::radians(camera.Zoom),
			static_cast<float>(SCR_WIDTH) / static_cast<float>(SCR_HEIGHT),
			0.1f, 100.0f);
		glm::mat4 view = camera.GetViewMatrix();

		// Chão: o cubo do OpenGL tem tamanho 1, então escala para 20 x 0,5 x 20
		glm::mat4 floorModel(1.0f);
		floorModel = glm::translate(floorModel, glm::vec3(0.0f, -0.25f, 0.0f));
		floorModel = glm::scale(floorModel, glm::vec3(20.0f, 0.5f, 20.0f));


		// =========================================================
		// MODO MALHA: o que o OpenGL desenha (malha visual com textura)
		// =========================================================
		if (drawMesh)
		{
			glActiveTexture(GL_TEXTURE0);
			glBindTexture(GL_TEXTURE_2D, texture1);
			glActiveTexture(GL_TEXTURE1);
			glBindTexture(GL_TEXTURE_2D, texture2);

			ourShader.use();
			ourShader.setMat4("projection", projection);
			ourShader.setMat4("view", view);

			glBindVertexArray(VAO);

			// chão
			ourShader.setMat4("model", floorModel);
			glDrawArrays(GL_TRIANGLES, 0, 36);

			// cubo (posição E rotação da ODE)
			ourShader.setMat4("model", BodyModel(cubeBody));
			glDrawArrays(GL_TRIANGLES, 0, 36);

			// parede de caixas
			for (dBodyID wall : wallBodies)
			{
				ourShader.setMat4("model", BodyModel(wall));
				glDrawArrays(GL_TRIANGLES, 0, 36);
			}

			// cubinhos soltos sobre os furos
			for (dBodyID c : dropBodies)
			{
				ourShader.setMat4("model", BodyModel(c) * glm::scale(glm::mat4(1.0f), glm::vec3(kDropHalf * 2.0f)));
				glDrawArrays(GL_TRIANGLES, 0, 36);
			}

			// peça(s) complexa(s) (malha dinâmica)
			glBindVertexArray(partVAO);
			for (dBodyID p : partBodies)
			{
				ourShader.setMat4("model", BodyModel(p));
				glDrawElements(GL_TRIANGLES, (GLsizei)part.indices.size(), GL_UNSIGNED_INT, 0);
			}
		}


		// =========================================================
		// MODO COLISÃO: o que a ODE usa de verdade (formas de colisão)
		// =========================================================
		if (drawCollision)
		{
			glUseProgram(flatProgram);
			glUniformMatrix4fv(flatProjLoc, 1, GL_FALSE, glm::value_ptr(projection));
			glUniformMatrix4fv(flatViewLoc, 1, GL_FALSE, glm::value_ptr(view));

			auto setModel = [&](const glm::mat4& m)
				{
					glUniformMatrix4fv(flatModelLoc, 1, GL_FALSE, glm::value_ptr(m));
				};
			auto setColor = [&](const glm::vec3& c)
				{
					glUniform3f(flatColorLoc, c.x, c.y, c.z);
				};
			// corpo adormecido (auto-disable) = cor mais escura
			auto shade = [&](dBodyID body, const glm::vec3& c)
				{
					return dBodyIsEnabled(body) ? c : c * 0.4f;
				};

			const glm::vec3 kBoxColor(0.2f, 1.0f, 0.3f);    // verde: caixa (convexa)
			const glm::vec3 kMeshColor(1.0f, 0.55f, 0.1f);  // laranja: malha de triângulos
			const glm::vec3 kMassColor(0.2f, 0.85f, 1.0f);  // ciano: caixa só de massa/inércia
			const glm::vec3 kFloorColor(0.6f, 0.65f, 0.75f);

			// pequena folga para as linhas não "brigarem" com as faces texturizadas
			const glm::mat4 kGrow = glm::scale(glm::mat4(1.0f), glm::vec3(1.004f));

			// --- caixas de colisão (arestas) ---
			glBindVertexArray(lineCubeVAO);

			// chão (estático): cinza se for caixa; laranja se for malha estática
			setModel(floorModel * kGrow);
			setColor(kFloorAsStaticMesh ? kMeshColor : kFloorColor);
			glDrawArrays(GL_LINES, 0, 24);

			// cubo
			setModel(BodyModel(cubeBody) * kGrow);
			setColor(shade(cubeBody, kBoxColor));
			glDrawArrays(GL_LINES, 0, 24);

			// parede
			for (dBodyID wall : wallBodies)
			{
				setModel(BodyModel(wall) * kGrow);
				setColor(shade(wall, kBoxColor));
				glDrawArrays(GL_LINES, 0, 24);
			}

			// cubinhos soltos sobre os furos (também são caixas convexas)
			for (dBodyID c : dropBodies)
			{
				setModel(BodyModel(c) * glm::scale(glm::mat4(1.0f), glm::vec3(kDropHalf * 2.0f)));
				setColor(shade(c, kBoxColor));
				glDrawArrays(GL_LINES, 0, 24);
			}

			// caixa usada SÓ para massa e inércia da peça (não participa da colisão)
			for (dBodyID p : partBodies)
			{
				setModel(BodyModel(p) * glm::scale(glm::mat4(1.0f), partExtents));
				setColor(shade(p, kMassColor));
				glDrawArrays(GL_LINES, 0, 24);
			}

			// --- malha de triângulos que a ODE (trimesh) usa na colisão da peça ---
			glBindVertexArray(partVAO);
			glPolygonMode(GL_FRONT_AND_BACK, GL_LINE);
			glEnable(GL_POLYGON_OFFSET_LINE);
			glPolygonOffset(-1.0f, -1.0f);

			for (dBodyID p : partBodies)
			{
				setModel(BodyModel(p));
				setColor(shade(p, kMeshColor));
				glDrawElements(GL_TRIANGLES, (GLsizei)part.indices.size(), GL_UNSIGNED_INT, 0);
			}

			glDisable(GL_POLYGON_OFFSET_LINE);
			glPolygonMode(GL_FRONT_AND_BACK, GL_FILL);
		}

		glfwSwapBuffers(window);
		glfwPollEvents();
	}

	physicsTimer.PrintSummary("ODE");

	// ---------------------------------------------------------
	// Cleanup OpenGL resources
	// ---------------------------------------------------------
	glDeleteVertexArrays(1, &VAO);
	glDeleteBuffers(1, &VBO);
	glDeleteVertexArrays(1, &partVAO);
	glDeleteBuffers(1, &partVBO);
	glDeleteBuffers(1, &partEBO);
	glDeleteVertexArrays(1, &lineCubeVAO);
	glDeleteBuffers(1, &lineCubeVBO);
	glDeleteProgram(flatProgram);
	glDeleteTextures(1, &texture1);
	glDeleteTextures(1, &texture2);

	// ---------------------------------------------------------
	// Cleanup ODE
	// Ordem: contatos -> espaço (apaga as geometrias) -> dados dos trimeshes -> mundo (apaga os corpos)
	// ---------------------------------------------------------
	dJointGroupDestroy(gContactGroup);
	dSpaceDestroy(gSpace);

	for (OdeMeshStorage* storage : store.meshStorages)
	{
		dGeomTriMeshDataDestroy(storage->data);
		delete storage;
	}

	dWorldDestroy(gWorld);
	dCloseODE();

	glfwDestroyWindow(window);
	glfwTerminate();

	return 0;
}


// chamado quando o modo de visualização muda (título da janela + legenda no console)
static void OnViewModeChanged(GLFWwindow* window)
{
	std::string title = "ODE | ";

	if (gOverlay)
		title += "SOBREPOSICAO: malha + corpo de colisao";
	else if (gCollisionView)
		title += "CORPO DE COLISAO (ODE)";
	else
		title += "MALHA (visual)";

	title += "  [B = alterna, O = sobrepoe, ESPACO = cubo no furo]";
	glfwSetWindowTitle(window, title.c_str());

	std::cout << "\n=== " << title << " ===" << std::endl;
	if (gCollisionView || gOverlay)
	{
		std::cout << "  Verde   = caixas (dCreateBox, forma convexa) - colidem\n"
			<< "  Laranja = malha de triangulos da peca (dCreateTriMesh) - colide";
		if (kFloorAsStaticMesh)
			std::cout << "\n            (o chao tambem e malha: trimesh sem corpo, 12 triangulos)";
		std::cout << "\n"
			<< "  Ciano   = caixa usada so para massa/inercia da peca - NAO colide\n";
		if (!kFloorAsStaticMesh)
			std::cout << "  Cinza   = chao (estatico)\n";
		std::cout << "  Cores escuras = corpo adormecido (auto-disable)" << std::endl;
	}
	else
	{
		std::cout << "  Malha visual: o que o OpenGL desenha (texturas). A fisica nao a enxerga." << std::endl;
	}
}


// process all input: query GLFW whether relevant keys are pressed/released this frame and react accordingly
void processInput(GLFWwindow* window)
{
	if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
		glfwSetWindowShouldClose(window, true);

	if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
		camera.ProcessKeyboard(FORWARD, deltaTime);
	if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
		camera.ProcessKeyboard(BACKWARD, deltaTime);
	if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
		camera.ProcessKeyboard(LEFT, deltaTime);
	if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
		camera.ProcessKeyboard(RIGHT, deltaTime);

	// B alterna malha <-> colisão; O liga/desliga a sobreposição.
	// Só reage no momento em que a tecla é apertada (não repete enquanto segura).
	static bool bWasDown = false;
	static bool oWasDown = false;

	const bool bDown = glfwGetKey(window, GLFW_KEY_B) == GLFW_PRESS;
	if (bDown && !bWasDown)
	{
		gCollisionView = !gCollisionView;
		OnViewModeChanged(window);
	}
	bWasDown = bDown;

	const bool oDown = glfwGetKey(window, GLFW_KEY_O) == GLFW_PRESS;
	if (oDown && !oWasDown)
	{
		gOverlay = !gOverlay;
		OnViewModeChanged(window);
	}
	oWasDown = oDown;

	// ESPAÇO solta um cubo sobre um furo (reage só ao apertar, não ao segurar)
	static bool spaceWasDown = false;
	const bool spaceDown = glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS;
	if (spaceDown && !spaceWasDown)
		gDropRequested = true;
	spaceWasDown = spaceDown;
}


// glfw: whenever the window size changed (by OS or user resize) this callback function execute
void framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
	glViewport(0, 0, width, height);
}

// glfw: whenever the mouse moves, this callback is called
void mouse_callback(GLFWwindow* window, double xposIn, double yposIn)
{
	float xpos = static_cast<float>(xposIn);
	float ypos = static_cast<float>(yposIn);

	if (firstMouse)
	{
		lastX = xpos;
		lastY = ypos;
		firstMouse = false;
	}

	float xoffset = xpos - lastX;
	float yoffset = lastY - ypos; // reversed since y-coordinates go from bottom to top

	lastX = xpos;
	lastY = ypos;

	camera.ProcessMouseMovement(xoffset, yoffset);
}

// glfw: whenever the mouse scroll wheel scrolls, this callback is called
void scroll_callback(GLFWwindow* window, double xoffset, double yoffset)
{
	camera.ProcessMouseScroll(static_cast<float>(yoffset));
}
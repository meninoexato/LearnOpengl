#pragma once

// =====================================================================
// Cronômetro da física, IDÊNTICO nos testes Jolt e Bullet.
// Coloque este arquivo na mesma pasta dos dois main.cpp e use #include "physics_timer.h".
//
// Como usar no loop de renderização:
//     PhysicsTimer physicsTimer("Jolt");      // antes do loop (ou "Bullet")
//     ...
//     physicsTimer.Begin();                   // imediatamente ANTES de avançar a física
//     ... avanço da física ...
//     physicsTimer.End(passosDesteFrame, currentFrame);   // imediatamente DEPOIS
//     ...
//     physicsTimer.PrintSummary();            // depois do loop
//
// O que é medido: só o avanço da física do frame (nada de desenho, nada da criação
// de corpos do teste do furo). Tudo é calculado da mesma forma nas duas engines.
// =====================================================================

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <numeric>
#include <string>
#include <vector>

class PhysicsTimer
{
public:
	// warmupSeconds: tempo ignorado no começo do loop (primeiros contatos, caches frios)
	// windowSeconds: duração da janela de medição (igual nas duas engines)
	explicit PhysicsTimer(const char* engineName, float warmupSeconds = 1.0f, float windowSeconds = 15.0f)
		: m_name(engineName), m_warmup(warmupSeconds), m_window(windowSeconds)
	{
	}

	// Chame imediatamente ANTES de avançar a física do frame.
	void Begin()
	{
		m_t0 = Clock::now();
	}

	// Chame imediatamente DEPOIS.
	// stepsThisFrame = quantos passos de 1/60 s a física executou neste frame.
	// nowSeconds     = tempo atual em segundos (glfwGetTime / currentFrame).
	void End(int stepsThisFrame, float nowSeconds)
	{
		const double ms = std::chrono::duration<double, std::milli>(Clock::now() - m_t0).count();

		if (!m_started)
		{
			m_started = true;
			m_startSeconds = nowSeconds;
			m_lastReport = nowSeconds;
		}
		const float t = nowSeconds - m_startSeconds;   // tempo desde o 1º frame do loop
		m_lastT = t;

		// ---------- linha a cada 1 segundo ----------
		m_msTotal += ms;
		m_msWorst = std::max(m_msWorst, ms);
		m_frames += 1;
		m_steps += stepsThisFrame;

		if (nowSeconds - m_lastReport >= 1.0f)
		{
			std::printf("[%s] Fisica: media %.3f ms/frame | pior frame %.3f ms | %d passos",
				m_name.c_str(), m_msTotal / m_frames, m_msWorst, m_steps);
			if (m_steps > 0)
				std::printf(" (%.3f ms/passo)", m_msTotal / m_steps);
			std::printf(" | %d frames\n", m_frames);
			std::fflush(stdout);

			m_msTotal = 0.0;
			m_msWorst = 0.0;
			m_frames = 0;
			m_steps = 0;
			m_lastReport = nowSeconds;
		}

		// ---------- janela fixa de medição (mesma nas duas engines) ----------
		if (m_summaryPrinted)
			return;

		if (t >= m_warmup && t < m_warmup + m_window)
		{
			m_winFrames += 1;
			m_winSteps += stepsThisFrame;
			m_winMsTotal += ms;
			m_winMsWorst = std::max(m_winMsWorst, ms);

			// 1 amostra por frame que rodou física: custo médio de um passo neste frame
			if (stepsThisFrame > 0)
				m_samples.push_back(ms / stepsThisFrame);
		}
		else if (t >= m_warmup + m_window)
		{
			PrintSummary();
		}
	}

	// Imprime o resumo da janela (só uma vez). Chame também depois do loop,
	// para o caso de a janela ser fechada antes do fim da medição.
	void PrintSummary()
	{
		if (m_summaryPrinted)
			return;
		m_summaryPrinted = true;

		const bool complete = m_lastT >= m_warmup + m_window;

		std::vector<double> s = m_samples;
		std::sort(s.begin(), s.end());
		auto pct = [&](double p) -> double
			{
				return s.empty() ? 0.0 : s[(size_t)(p * (double)(s.size() - 1))];
			};
		const double mean = s.empty() ? 0.0 : std::accumulate(s.begin(), s.end(), 0.0) / (double)s.size();

		std::printf("\n========== RESUMO DA FISICA: %s ==========\n", m_name.c_str());
		std::printf(" janela: de %.1f s a %.1f s depois do inicio do loop%s\n",
			m_warmup, m_warmup + m_window, complete ? "" : "  (INCOMPLETA: o programa foi fechado antes)");
		std::printf(" frames: %d | passos de fisica: %d\n", m_winFrames, m_winSteps);
		if (m_winFrames > 0)
			std::printf(" ms/frame: media %.3f | pior %.3f\n", m_winMsTotal / m_winFrames, m_winMsWorst);
		if (!s.empty())
			std::printf(" ms/passo (1 amostra por frame com passos): media %.3f | mediana %.3f | p95 %.3f | p99 %.3f | max %.3f\n",
				mean, pct(0.50), pct(0.95), pct(0.99), s.back());
		std::printf(" tempo total de fisica na janela: %.1f ms\n", m_winMsTotal);
		std::printf("==============================================\n\n");
		std::fflush(stdout);
	}

private:
	using Clock = std::chrono::steady_clock;   // relógio monotônico (não "pula" para trás)

	std::string m_name;
	float m_warmup;
	float m_window;

	Clock::time_point m_t0{};
	bool m_started = false;
	float m_startSeconds = 0.0f;
	float m_lastT = 0.0f;
	float m_lastReport = 0.0f;
	bool m_summaryPrinted = false;

	// período de 1 segundo
	double m_msTotal = 0.0;
	double m_msWorst = 0.0;
	int m_frames = 0;
	int m_steps = 0;

	// janela fixa
	double m_winMsTotal = 0.0;
	double m_winMsWorst = 0.0;
	int m_winFrames = 0;
	int m_winSteps = 0;
	std::vector<double> m_samples;
};
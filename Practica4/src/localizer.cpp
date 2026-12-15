#include "localizer.h"
#include <algorithm>
#include <cmath>

Localizer::Localizer(const RoomLayout &room) : room_(room) {}

std::vector<Eigen::Vector2f> Localizer::to_world(const std::vector<Corner> &detected_robot, const Pose2D &pose) const
{
    // TODO (1): p_world = R(theta) * p_robot + t for every detected corner, in the same order (Eigen::Rotation2Df).
    const Eigen::Affine2f T = Eigen::Translation2f(pose.x, pose.y) * Eigen::Rotation2Df(pose.theta);

    std::vector<Eigen::Vector2f> world;
    world.reserve(detected_robot.size());
    for (const auto &c : detected_robot)
        world.push_back(T * c.p);
    return world;
}

std::vector<Localizer::Match> Localizer::associate(const std::vector<Corner> &detected_robot,
                                                   const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (2): list every (detected, nominal) pair with equal convexity and distance < GATE. Sort by distance and take
    //           pairs greedily, closest first, using each detected and each nominal corner at most once.
    struct Candidate { float dist; int d; int n; };

    const auto &nominal = room_.corners();

    // 1. Todos los pares (detectada, nominal) con la misma convexidad y distancia < GATE
    std::vector<Candidate> candidates;
    for (int d = 0; d < static_cast<int>(world.size()); ++d)
        for (int n = 0; n < static_cast<int>(nominal.size()); ++n)
        {
            if (detected_robot[d].convex != nominal[n].convex)
                continue;
            const float dist = (world[d] - nominal[n].p).norm();
            if (dist < GATE)
                candidates.push_back({dist, d, n});
        }

    // 2. Ordenar por distancia (desempate por índices para que sea determinista)
    std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b)
    {
        if (a.dist != b.dist) return a.dist < b.dist;
        if (a.d != b.d) return a.d < b.d;
        return a.n < b.n;
    });

    // 3. Greedy: de más cercano a más lejano, usando cada esquina una sola vez
    std::vector<bool> used_d(world.size(), false);
    std::vector<bool> used_n(nominal.size(), false);
    std::vector<Match> matches;
    for (const auto &c : candidates)
    {
        if (used_d[c.d] || used_n[c.n])
            continue;
        used_d[c.d] = true;
        used_n[c.n] = true;
        matches.emplace_back(c.d, c.n);
    }
    return matches;
}

Pose2D Localizer::fit_rigid(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                            const Pose2D &pose) const
{
    // TODO (3): the rigid motion that best superimposes the matched world points d_i on their nominal corners n_i.
    //           Centroids cd, cn; dtheta = atan2( sum cross(d_i - cd, n_i - cn), sum dot(d_i - cd, n_i - cn) ).
    //           The correction maps a world point q to R(dtheta) (q - cd) + cn: apply it to the robot position, and
    //           add dtheta to the heading (wrap it with wrap_angle).
    if (matches.size() < 2)
        return pose;                                    // con < 2 pares el giro no está definido

    const auto &nominal = room_.corners();

    // Centroides de las esquinas detectadas (en el mundo) y de las nominales
    Eigen::Vector2f cd = Eigen::Vector2f::Zero(), cn = Eigen::Vector2f::Zero();
    for (const auto &[d, n] : matches)
    {
        cd += world[d];
        cn += nominal[n].p;
    }
    cd /= static_cast<float>(matches.size());
    cn /= static_cast<float>(matches.size());

    // dtheta = atan2(sum cross, sum dot) de los vectores centrados
    float sum_dot = 0.f, sum_cross = 0.f;
    for (const auto &[d, n] : matches)
    {
        const Eigen::Vector2f a = world[d] - cd;
        const Eigen::Vector2f b = nominal[n].p - cn;
        sum_dot += a.dot(b);
        sum_cross += a.x() * b.y() - a.y() * b.x();
    }
    const float dtheta = std::atan2(sum_cross, sum_dot);

    // Corrección C: q -> R(dtheta) (q - cd) + cn
    const Eigen::Affine2f C = Eigen::Translation2f(cn) * Eigen::Rotation2Df(dtheta) * Eigen::Translation2f(-cd);

    // T_new = C * T
    const Eigen::Affine2f T = Eigen::Translation2f(pose.x, pose.y) * Eigen::Rotation2Df(pose.theta);
    const Eigen::Affine2f T_new = C * T;

    Pose2D out = pose;
    const Eigen::Vector2f pos = T_new.translation();
    out.x = pos.x();
    out.y = pos.y();
    out.theta = wrap_angle(Eigen::Rotation2Df(T_new.linear()).angle());
    return out;
}

Pose2D Localizer::fit_translation(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world,
                                  const Pose2D &pose) const
{
    // TODO (4): with one match the rotation is unobservable. Shift the robot by n - d (nominal minus detected world
    //           point) and keep theta.
    if (matches.empty())
        return pose;                                    // sin pares no hay nada que corregir

    const auto &[d, n] = matches.front();
    const Eigen::Vector2f shift = room_.corners()[n].p - world[d];   // nominal - detectada

    Pose2D out = pose;
    out.x += shift.x();
    out.y += shift.y();                                 // theta se mantiene
    return out;
}

float Localizer::rms(const std::vector<Match> &matches, const std::vector<Eigen::Vector2f> &world) const
{
    // TODO (5): root mean square of |d_i - n_i| over the matches (mm).
    if (matches.empty())
        return 0.f;                                     // evita dividir entre 0

    float sum_sq = 0.f;
    for (const auto &[d, n] : matches)
        sum_sq += (world[d] - room_.corners()[n].p).squaredNorm();

    return std::sqrt(sum_sq / static_cast<float>(matches.size()));
}

// Stage 1: known correspondences. Pair the detected corners with the room corners once, at the predicted pose, and fit.
TrackResult Localizer::track(const std::vector<Corner> &detected_robot, const Pose2D &predicted)
{
    TrackResult result;
    result.pose = predicted;

    // TODO (5): to_world with the predicted pose, then associate once. No match: return the prediction unchanged.
    //           Fit with fit_translation (1 match) or fit_rigid (>= 2) and set result.pose and result.matched.
    //           result.rms: project the detected corners again with the new pose and call rms on the SAME matches
    //           (do not associate again).

    // 1. Proyectar las esquinas detectadas con la pose predicha y asociar una sola vez
    const std::vector<Eigen::Vector2f> world = to_world(detected_robot, predicted);
    const std::vector<Match> matches = associate(detected_robot, world);
    if (matches.empty())
        return result;                                  // sin pares: se devuelve la predicción tal cual

    // 2. Ajuste: traslación con 1 par, rígido con >= 2
    result.pose = (matches.size() == 1) ? fit_translation(matches, world, predicted)
                                        : fit_rigid(matches, world, predicted);
    result.matched = static_cast<int>(matches.size());

    // 3. RMS en la pose nueva, con los MISMOS pares (sin volver a asociar)
    const std::vector<Eigen::Vector2f> world_new = to_world(detected_robot, result.pose);
    result.rms = rms(matches, world_new);

    return result;
    
}

std::vector<Localizer::Hypothesis> Localizer::make_hypotheses(const std::vector<Corner> &detected_robot) const
{
    // TODO (6): one hypothesis for every pair (detected corner i, nominal corner j) of the same convexity.
    //           If they are the same physical corner, the bisectors fix the heading: bisector_j = R(theta) * bisector_i.
    //           Then the positions fix the translation: p_j = R(theta) * p_i + t.
    const auto &nominal = room_.corners();

    std::vector<Hypothesis> hyps;
    hyps.reserve(detected_robot.size() * nominal.size());

    for (const auto &di : detected_robot)
        for (const auto &nj : nominal)
        {
            if (di.convex != nj.convex)
                continue;

            // Rumbo: bisector_j = R(theta) * bisector_i  ->  theta = ángulo de bisector_i a bisector_j
            const float dot = di.bisector.dot(nj.bisector);
            const float cross = di.bisector.x() * nj.bisector.y() - di.bisector.y() * nj.bisector.x();
            const float theta = std::atan2(cross, dot);

            // Traslación: p_j = R(theta) * p_i + t  ->  t = p_j - R(theta) * p_i
            const Eigen::Vector2f t = nj.p - Eigen::Rotation2Df(theta) * di.p;

            Hypothesis h;
            h.pose.x = t.x();
            h.pose.y = t.y();
            h.pose.theta = theta;               // atan2 ya devuelve un valor en (-pi, pi]
            hyps.push_back(h);                  // score y rms los rellena score_hypothesis
        }
    return hyps;
}

void Localizer::score_hypothesis(const std::vector<Corner> &detected_robot, Hypothesis &h) const
{
    // TODO (7): project the detected corners with h.pose, associate them, and set h.score (number of matches) and h.rms
    //           (0 when there are no matches).
    // h.score = 0;
    // h.rms = 0;
    // Proyectar las esquinas detectadas con la pose de la hipótesis y asociarlas con las nominales
    const std::vector<Eigen::Vector2f> world = to_world(detected_robot, h.pose);
    const std::vector<Match> matches = associate(detected_robot, world);

    h.score = static_cast<int>(matches.size());
    h.rms = matches.empty() ? 0.f : rms(matches, world);   // 0 si no hay pares
}

bool Localizer::better(const Hypothesis &a, const Hypothesis &b)
{
    // TODO (7): a is better than b with a higher score; on equal scores, with a lower rms.
     // Mayor score gana; con score igual, gana el menor rms
    if (a.score != b.score)
        return a.score > b.score;
    return a.rms < b.rms;
}

// Stage 2: pose without a prior.
std::optional<Pose2D> Localizer::globalize(const std::vector<Corner> &detected_robot)
{
    // TODO (8): with fewer than MIN_SCORE corners return nullopt. Otherwise: make_hypotheses, score each one,
    //           keep the best according to better(); if its score < MIN_SCORE return nullopt; else refine its pose
    //           with track() and return the refined pose.
    // Con menos de MIN_SCORE esquinas no hay fix global posible
    if (static_cast<int>(detected_robot.size()) < MIN_SCORE)
        return std::nullopt;

    // Generar hipótesis y puntuar cada una
    std::vector<Hypothesis> hyps = make_hypotheses(detected_robot);
    if (hyps.empty())
        return std::nullopt;

    for (auto &h : hyps)
        score_hypothesis(detected_robot, h);

    // Quedarse con la mejor según better()
    const Hypothesis *best = &hyps.front();
    for (const auto &h : hyps)
        if (better(h, *best))
            best = &h;

    if (best->score < MIN_SCORE)
        return std::nullopt;

    // Refinar la pose ganadora con track() y devolverla
    return track(detected_robot, best->pose).pose;
}

// Given utility, already implemented: wraps an angle to (-pi, pi].
float Localizer::wrap_angle(float a)
{
    const float two_pi = 2.f * static_cast<float>(M_PI);
    a = std::fmod(a, two_pi);
    if (a > static_cast<float>(M_PI)) a -= two_pi;
    if (a <= -static_cast<float>(M_PI)) a += two_pi;
    return a;
}

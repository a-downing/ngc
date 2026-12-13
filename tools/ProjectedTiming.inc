// Reuse GroupTiming.inc to validate and publish shorter windows atomically.
if (project && correctionPass > 0 && settings.applySampledCorrections && !materializationCorrection) {
    for (std::size_t i = 0; i < localPieces.size(); ++i) {
        localPieces[i].maximumAcceleration = original[i].acceleration;
        localPieces[i].maximumJerk = original[i].jerk;
    }

    const auto refine = [&](std::size_t first, std::size_t end) {
        const auto start = boundaryStates[first];
        const auto finish = boundaryStates[end];
        auto cap = original[first];
        double length = 0;
        double old = 0;
        double speed = localPieces[first].maximumVelocity;
        bool corrected = false;
        for (auto i = first; i < end; ++i) {
            const auto &piece = localPieces[i];
            speed = std::min(speed, piece.maximumVelocity);
            cap.acceleration = std::min(cap.acceleration, piece.maximumAcceleration);
            cap.jerk = std::min(cap.jerk, piece.maximumJerk);
            length += piece.length;
            old += transitions[i].duration();
            corrected |= correctedPieces[i];
        }
        if (!corrected || length >= speed * (old - 1e-8) || std::max(start.velocity, finish.velocity) > speed) {
            return;
        }

        for (int attempt = 0; attempt < 5; ++attempt) {
            const auto candidate = m_implementation->transitionPlanner.solveSpeculative({
                .piece = localPieces[first].id,
                .length = length,
                .beginning = start,
                .ending = finish,
                .maximumVelocity = speed,
                .maximumAcceleration = cap.acceleration,
                .maximumJerk = cap.jerk,
            });
            if (!candidate || candidate->duration() + 1e-8 >= old) {
                break;
            }

            const auto previous = cap;
            target = &cap;
            const bool accepted = publish(first, end, old, *candidate);
            target = nullptr;
            if (accepted || cap.acceleration <= 0 || cap.jerk <= 0 ||
                (previous.acceleration == cap.acceleration && previous.jerk == cap.jerk)) {
                break;
            }
        }
    };

    for (std::size_t width : {4, 3, 2, 1}) {
        for (std::size_t i = 0; i + width <= localPieces.size(); ++i) {
            refine(i, i + width);
        }
    }
}

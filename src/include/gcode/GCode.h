#pragma once

#include <cmath>
#include <utility>
#include <vector>
#include <optional>
#include <format>
#include <print>

#include "parser/Token.h"
#include "parser/Expression.h"
#include "parser/Statement.h"
#include "utils.h"

namespace ngc {
#include "gcode/gcode.gen.h"
#include "gcode/mcode.gen.h"
}

namespace ngc {
    inline std::optional<int> convertExactInteger(const double real, const int minimum, const int maximum) {
        if (!std::isfinite(real) || real < static_cast<double>(minimum)
            || real > static_cast<double>(maximum) || std::trunc(real) != real) {
            return std::nullopt;
        }

        return static_cast<int>(real);
    }

    inline GCode coordsys(const int i) {
        switch(i) {
            case 1: return GCode::G54;
            case 2: return GCode::G55;
            case 3: return GCode::G56;
            case 4: return GCode::G57;
            case 5: return GCode::G58;
            case 6: return GCode::G59;
            case 7: return GCode::G59_1;
            case 8: return GCode::G59_2;
            case 9: return GCode::G59_3;
        }

        throw std::runtime_error(std::format("invalid coordinate system number {}", i));
    }

    inline int coordsys(const GCCoord code) {
        switch(code) {
            case GCCoord::G54: return 1;
            case GCCoord::G55: return 2;
            case GCCoord::G56: return 3;
            case GCCoord::G57: return 4;
            case GCCoord::G58: return 5;
            case GCCoord::G59: return 6;
            case GCCoord::G59_1: return 7;
            case GCCoord::G59_2: return 8;
            case GCCoord::G59_3: return 9;
        }

        PANIC("invalid coordinate system: {}", name(code));
    }

    enum class Letter {
        A, B, C, D, F, G, H, I, J, K, L, M, N, O, P, Q, R, S, T, X, Y, Z
    };

    inline const char *name(const Letter letter) {
        switch(letter) {
            case Letter::A: return "A";
            case Letter::B: return "B";
            case Letter::C: return "C";
            case Letter::D: return "D";
            case Letter::F: return "F";
            case Letter::G: return "G";
            case Letter::H: return "H";
            case Letter::I: return "I";
            case Letter::J: return "J";
            case Letter::K: return "K";
            case Letter::L: return "L";
            case Letter::M: return "M";
            case Letter::N: return "N";
            case Letter::O: return "O";
            case Letter::P: return "P";
            case Letter::Q: return "Q";
            case Letter::R: return "R";
            case Letter::S: return "S";
            case Letter::T: return "T";
            case Letter::X: return "X";
            case Letter::Y: return "Y";
            case Letter::Z: return "Z";
        }

        PANIC("{}() missing case statement for Letter::{}", __func__, std::to_underlying(letter));
    }

    class Word {
        const WordExpression *m_expression;
        Letter m_letter;
        double m_real;

    public:
        Word(const WordExpression *expression, const Letter letter, const double real) : m_expression(expression), m_letter(letter), m_real(real) { }
        [[nodiscard]] const WordExpression *expression() const { return m_expression; }
        [[nodiscard]] Letter letter() const { return m_letter; }
        [[nodiscard]] double real() const { return m_real; }
        [[nodiscard]] std::string text() const { return std::format("{}{}", name(m_letter), m_real); }
    };

    class Block {
        const BlockStatement *m_statement;
        std::vector<Word> m_words;
    public:
        Block(const BlockStatement *statement, std::vector<Word> words) : m_statement(statement), m_words(std::move(words)) { }
        [[nodiscard]] const BlockStatement *statement() const { return m_statement; };
        [[nodiscard]] const std::vector<Word> &words() const { return m_words; }
        [[nodiscard]] bool blockDelete() const { return m_statement->blockDelete() != std::nullopt; }
    };

    inline GCode convertGCode(double real) {
        const auto encoded = convertExactInteger(real * 10.0, 0, 940);
        if (!encoded) {
            throw std::runtime_error(std::format("unsupported G-code G{}", real));
        }
        const int whole = *encoded / 10;
        const int fract = *encoded % 10;

        switch(whole) {
            case 0:
                switch(fract) {
                    case 0: return GCode::G0;
                }

                break;
            case 1:
                switch(fract) {
                    case 0: return GCode::G1;
                }

                break;
            case 10:
                switch(fract) {
                    case 0: return GCode::G10;
                }

                break;
            case 17:
                switch(fract) {
                    case 0: return GCode::G17;
                }

                break;
            case 18:
                switch(fract) {
                    case 0: return GCode::G18;
                }

                break;
            case 19:
                switch(fract) {
                    case 0: return GCode::G19;
                }

                break;
            case 2:
                switch(fract) {
                    case 0: return GCode::G2;
                }

                break;
            case 20:
                switch(fract) {
                    case 0: return GCode::G20;
                }

                break;
            case 21:
                switch(fract) {
                    case 0: return GCode::G21;
                }

                break;
            case 3:
                switch(fract) {
                    case 0: return GCode::G3;
                }

                break;
            case 38:
                switch(fract) {
                    case 3: return GCode::G38_3;
                }

                break;
            case 43:
                switch(fract) {
                    case 0: return GCode::G43;
                }

                break;
            case 49:
                switch(fract) {
                    case 0: return GCode::G49;
                }

                break;
            case 53:
                switch(fract) {
                    case 0: return GCode::G53;
                }

                break;
            case 54:
                switch(fract) {
                    case 0: return GCode::G54;
                }

                break;
            case 55:
                switch(fract) {
                    case 0: return GCode::G55;
                }

                break;
            case 56:
                switch(fract) {
                    case 0: return GCode::G56;
                }

                break;
            case 57:
                switch(fract) {
                    case 0: return GCode::G57;
                }

                break;
            case 58:
                switch(fract) {
                    case 0: return GCode::G58;
                }

                break;
            case 59:
                switch(fract) {
                    case 0: return GCode::G59;
                    case 1: return GCode::G59_1;
                    case 2: return GCode::G59_2;
                    case 3: return GCode::G59_3;
                }

                break;
            case 61:
                switch(fract) {
                    case 0: return GCode::G61;
                    case 1: return GCode::G61_1;
                }

                break;
            case 64:
                switch(fract) {
                    case 0: return GCode::G64;
                }

                break;
            case 90:
                switch(fract) {
                    case 0: return GCode::G90;
                    case 1: return GCode::G90_1;
                }

                break;
            case 91:
                switch(fract) {
                    case 0: return GCode::G91;
                    case 1: return GCode::G91_1;
                }

                break;
            case 93:
                switch(fract) {
                    case 0: return GCode::G93;
                }

                break;
            case 94:
                switch(fract) {
                    case 0: return GCode::G94;
                }

                break;
        }

        throw std::runtime_error(std::format("unsupported G-code G{}", real));
    }

    inline MCode convertMCode(const double real) {
        const auto encoded = convertExactInteger(real, 0, 30);
        if (!encoded) {
            throw std::runtime_error(std::format("unsupported M-code M{}", real));
        }

        switch(*encoded) {
            case 0: return MCode::M0;
            case 1: return MCode::M1;
            case 2: return MCode::M2;
            case 3: return MCode::M3;
            case 30: return MCode::M30;
            case 4: return MCode::M4;
            case 5: return MCode::M5;
            case 6: return MCode::M6;
        }

        throw std::runtime_error(std::format("unsupported M-code M{}", real));
    }

    constexpr Letter convertLetter(const Token::Kind kind) {
        switch(kind) {
            case Token::Kind::A: return Letter::A;
            case Token::Kind::B: return Letter::B;
            case Token::Kind::C: return Letter::C;
            case Token::Kind::D: return Letter::D;
            case Token::Kind::F: return Letter::F;
            case Token::Kind::G: return Letter::G;
            case Token::Kind::H: return Letter::H;
            case Token::Kind::I: return Letter::I;
            case Token::Kind::J: return Letter::J;
            case Token::Kind::K: return Letter::K;
            case Token::Kind::L: return Letter::L;
            case Token::Kind::M: return Letter::M;
            case Token::Kind::N: return Letter::N;
            case Token::Kind::O: return Letter::O;
            case Token::Kind::P: return Letter::P;
            case Token::Kind::Q: return Letter::Q;
            case Token::Kind::R: return Letter::R;
            case Token::Kind::S: return Letter::S;
            case Token::Kind::T: return Letter::T;
            case Token::Kind::X: return Letter::X;
            case Token::Kind::Y: return Letter::Y;
            case Token::Kind::Z: return Letter::Z;
            default: break;
        }

        PANIC("can't convert token {} to Letter", name(kind));
    }

    class GCodeState {
    public:
        std::optional<GCMotion> modeMotion{};
        std::optional<GCPlane> modePlane{};
        std::optional<GCDist> modeDistance{};
        std::optional<GCArcDist> modeArcDistance{};
        std::optional<GCFeed> modeFeedrate{};
        std::optional<GCUnits> modeUnits{};
        std::optional<GCTLen> modeToolOffset{};
        std::optional<GCCoord> modeCoordSys{};
        std::optional<GCPath> modePath{};
        std::optional<double> pathTolerance{};
        std::optional<MCSpindle> modeSpindle{};

        std::optional<GCNonModal> nonModal{};
        std::optional<MCStop> modeStop{};
        std::optional<MCToolChange> modeToolChange{};

        std::optional<double> A, B, C, D, F, H, I, J, K, L, P, Q, R, S, T, X, Y, Z;

    public:
        static GCodeState makeDefault() {
            GCodeState state;
            state.affectState(GCode::G0);
            state.affectState(GCode::G17);
            state.affectState(GCode::G90);
            state.affectState(GCode::G91_1);
            state.affectState(GCode::G94);
            state.affectState(GCode::G20);
            state.affectState(GCode::G49);
            state.affectState(GCode::G54);
            state.affectState(GCode::G61_1);
            state.affectState(MCode::M5);
            return state;
        }

        bool empty() const {
            if(modeMotion) { return false; }
            if(modePlane) { return false; }
            if(modeDistance) { return false; }
            if(modeArcDistance) { return false; }
            if(modeFeedrate) { return false; }
            if(modeUnits) { return false; }
            if(modeToolOffset) { return false; }
            if(modeCoordSys) { return false; }
            if(modePath) { return false; }
            if(modeSpindle) { return false; }

            if(nonModal) { return false; }
            if(modeStop) { return false; }
            if(modeToolChange) { return false; }

            if(A || B || C || D || F || H || I || J || K || L || P || Q || R || S || T || X || Y || Z) { return false; }

            return true;
        }
        
        std::expected<void, std::string_view> valid() const {
            if(!modeMotion) { return std::unexpected("missing motion mode"); }
            if(!modePlane) { return std::unexpected("missing plane mode"); }
            if(!modeDistance) { return std::unexpected("missing distance mode"); }
            if(!modeArcDistance) { return std::unexpected("missing arc distance mode"); }
            if(!modeFeedrate) { return std::unexpected("missing feedrate mode"); }
            if(!modeUnits) { return std::unexpected("missing units mode"); }
            if(!modeToolOffset) { return std::unexpected("missing tool offset mode"); }
            if(!modeCoordSys) { return std::unexpected("missing coordinate system"); }
            if(!modePath) { return std::unexpected("missing path mode"); }
            if(!modeSpindle) { return std::unexpected("missing spindle mode"); }

            return {};
        }

        void resetModal() {
            nonModal = std::nullopt;
            modeStop = std::nullopt;
            modeToolChange = std::nullopt;
            A = B = C = D = H = I = J = K = L = P = Q = R = X = Y = Z = std::nullopt;
        }

        [[nodiscard]] bool endsProgram() const {
            return modeStop == MCStop::M2 || modeStop == MCStop::M30;
        }

        static GCodeState decode(const Block &block) {
            GCodeState state;
            bool numbered = false;
            for (const auto &word : block.words()) {
                if (word.letter() == Letter::N && std::exchange(numbered, true)) {
                    throw std::runtime_error("duplicate N word");
                }
                state.affectState(word);
            }

            return state;
        }

        void affectState(const Word &word) {
            const auto assign = [&](std::optional<double> &slot) {
                if (slot) {
                    throw std::runtime_error(std::format("duplicate {} word", name(word.letter())));
                }
                // Integer selectors retain their more specific diagnostics.
                if (!std::isfinite(word.real()) && word.letter() != Letter::T
                    && word.letter() != Letter::H && word.letter() != Letter::P) {
                    throw std::runtime_error(std::format("{} must be finite", name(word.letter())));
                }
                slot = word.real();
            };
            switch (word.letter()) {
                case Letter::A: return assign(A);
                case Letter::B: return assign(B);
                case Letter::C: return assign(C);
                case Letter::D: return assign(D);
                case Letter::F: return assign(F);
                case Letter::G: return affectState(convertGCode(word.real()));
                case Letter::H: return assign(H);
                case Letter::I: return assign(I);
                case Letter::J: return assign(J);
                case Letter::K: return assign(K);
                case Letter::L: return assign(L);
                case Letter::M: return affectState(convertMCode(word.real()));
                case Letter::N:
                    if (!std::isfinite(word.real())) {
                        throw std::runtime_error("N must be finite");
                    }
                    return;
                case Letter::O: break;
                case Letter::P: return assign(P);
                case Letter::Q: return assign(Q);
                case Letter::R: return assign(R);
                case Letter::S: return assign(S);
                case Letter::T: return assign(T);
                case Letter::X: return assign(X);
                case Letter::Y: return assign(Y);
                case Letter::Z: return assign(Z);
            }

            throw std::runtime_error(std::format("unsupported word {}", word.text()));
        }

        template<typename Code>
        static void setCode(std::optional<Code> &slot, const Code code) {
            if (slot) {
                throw std::runtime_error(std::format("{} and {} belong to the same modal group",
                                                     name(*slot), name(code)));
            }
            slot = code;
        }

        void affectState(const GCode code) {
            switch(code) {
                case GCode::G0:
                case GCode::G1:
                case GCode::G2:
                case GCode::G3:
                case GCode::G38_3:
                    return setCode(modeMotion, static_cast<GCMotion>(code));
                case GCode::G17:
                case GCode::G18:
                case GCode::G19:
                    return setCode(modePlane, static_cast<GCPlane>(code));
                case GCode::G90:
                case GCode::G91:
                    return setCode(modeDistance, static_cast<GCDist>(code));
                case GCode::G90_1:
                case GCode::G91_1:
                    return setCode(modeArcDistance, static_cast<GCArcDist>(code));
                case GCode::G93:
                case GCode::G94:
                    return setCode(modeFeedrate, static_cast<GCFeed>(code));
                case GCode::G20:
                case GCode::G21:
                    return setCode(modeUnits, static_cast<GCUnits>(code));
                case GCode::G43:
                case GCode::G49:
                    return setCode(modeToolOffset, static_cast<GCTLen>(code));
                case GCode::G54:
                case GCode::G55:
                case GCode::G56:
                case GCode::G57:
                case GCode::G58:
                case GCode::G59:
                case GCode::G59_1:
                case GCode::G59_2:
                case GCode::G59_3:
                    return setCode(modeCoordSys, static_cast<GCCoord>(code));
                case GCode::G61:
                case GCode::G61_1:
                case GCode::G64:
                    return setCode(modePath, static_cast<GCPath>(code));
                case GCode::G53:
                case GCode::G10:
                    return setCode(nonModal, static_cast<GCNonModal>(code));
            }

            PANIC("invalid g-code {}", name(code));
        }

        void affectState(const MCode code) {
            switch(code) {
                case MCode::M0:
                case MCode::M1:
                case MCode::M2:
                case MCode::M30:
                    return setCode(modeStop, static_cast<MCStop>(code));
                case MCode::M3:
                case MCode::M4:
                case MCode::M5:
                    return setCode(modeSpindle, static_cast<MCSpindle>(code));
                case MCode::M6:
                    return setCode(modeToolChange, static_cast<MCToolChange>(code));
            }

            PANIC("invalid m-code {}", name(code));
        }
    };
}


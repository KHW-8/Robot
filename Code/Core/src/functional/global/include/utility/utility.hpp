// SymEngine
#include <eigen3/Eigen/Dense>
#include <symengine/basic.h>
#include <symengine/matrix.h>
#include <symengine/real_double.h>
#include <symengine/symengine_rcp.h>

inline auto get_value(SymEngine::RCP<const SymEngine::Basic> element) -> double {
    double value = 0;

    switch (element->get_type_code()) {
    case SymEngine::SYMENGINE_INTEGER:
        value = dynamic_cast<const SymEngine::Integer*>(element.get())->as_int();
        break;
    case SymEngine::SYMENGINE_REAL_DOUBLE:
        value = dynamic_cast<const SymEngine::RealDouble*>(element.get())->as_double();
        break;
    default: 
        break;
    }

    return value;
}

inline auto to_eigen_matrix(SymEngine::DenseMatrix m) -> std::pair<bool, Eigen::Matrix4d> {
    Eigen::Matrix4d matrix;

    for (size_t i = 0; i < m.nrows(); i++) {
        for (size_t j = 0; j < m.ncols(); j++) {
            if (!SymEngine::is_a_Number(*m.get(i, j))) 
                return { false, matrix };
            else
                matrix(i, j) = get_value(m.get(i, j));
        }
    }

    return { true, matrix };
}
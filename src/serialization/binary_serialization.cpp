/* -----------------------------------------------------------------------------
 * Copyright 2022 Massachusetts Institute of Technology.
 * All Rights Reserved
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *  1. Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *
 *  2. Redistributions in binary form must reproduce the above copyright notice,
 *     this list of conditions and the following disclaimer in the documentation
 *     and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND
 * ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED
 * WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Research was sponsored by the United States Air Force Research Laboratory and
 * the United States Air Force Artificial Intelligence Accelerator and was
 * accomplished under Cooperative Agreement Number FA8750-19-2-1000. The views
 * and conclusions contained in this document are those of the authors and should
 * not be interpreted as representing the official policies, either expressed or
 * implied, of the United States Air Force or the U.S. Government. The U.S.
 * Government is authorized to reproduce and distribute reprints for Government
 * purposes notwithstanding any copyright notation herein.
 * -------------------------------------------------------------------------- */
#include "spark_dsg/serialization/binary_serialization.h"

#include <iomanip>
#include <stdexcept>

namespace spark_dsg::serialization {
namespace {

std::string dumpHex(const uint8_t* const ptr, size_t start, size_t end, size_t pos) {
  const size_t actual_start = (start / 16) * 16;
  const size_t actual_end = (end / 16) * 16;

  std::string result;
  for (size_t offset = actual_start; offset < actual_end; offset += 16) {
    std::string line;
    std::string hrline;
    for (size_t chr = 0; chr < 16; ++chr) {
      const auto index = offset + chr;
      if (index < start || index > end) {
        line += "--";
        hrline += ".";
      } else {
        const char value = *(ptr + offset + chr);
        line += std::format("{:02x}", value);
        hrline += (value >= 33 && value <= 126) ? value : '.';
      }

      if (chr < 15) {
        if (index == pos - 1 || index == pos) {
          line += "*";
        } else {
          line += chr == 7 ? "  " : " ";
        }
      }
    }

    result += std::format("0x{:08x}  {}  |{}|\n", offset, line, hrline);
  }

  return result;
}

}  // namespace

#define THROW_SERIALIZATION_ERROR(msg)                     \
  std::stringstream ss;                                    \
  ss << "[" << __FILE__ << ":" << __LINE__ << "] " << msg; \
  throw std::domain_error(ss.str())

#define SHOW_CASE(os, enum_value) \
  case enum_value:                \
    os << #enum_value;            \
    break

std::ostream& operator<<(std::ostream& out, PackType type) {
  switch (type) {
    SHOW_CASE(out, PackType::NIL);
    SHOW_CASE(out, PackType::FALSE);
    SHOW_CASE(out, PackType::TRUE);
    SHOW_CASE(out, PackType::FLOAT32);
    SHOW_CASE(out, PackType::FLOAT64);
    SHOW_CASE(out, PackType::UINT8);
    SHOW_CASE(out, PackType::UINT16);
    SHOW_CASE(out, PackType::UINT32);
    SHOW_CASE(out, PackType::UINT64);
    SHOW_CASE(out, PackType::INT8);
    SHOW_CASE(out, PackType::INT16);
    SHOW_CASE(out, PackType::INT32);
    SHOW_CASE(out, PackType::INT64);
    SHOW_CASE(out, PackType::STR32);
    SHOW_CASE(out, PackType::ARR32);
    SHOW_CASE(out, PackType::ARRXX);
    SHOW_CASE(out, PackType::ARRYY);
    default:
      out << "INVALID: " << std::hex << std::showbase << std::setw(2)
          << static_cast<int>(type);
      break;
  }
  return out;
}

BinarySerializer::BinarySerializer(std::vector<uint8_t>* buffer) : ref_(buffer) {}

void BinarySerializer::startDynamicArray() { write_type(PackType::ARRXX); }

void BinarySerializer::endDynamicArray() { write_type(PackType::ARRYY); }

void BinarySerializer::startFixedArray(size_t length) {
  if (length > std::numeric_limits<uint32_t>::max()) {
    THROW_SERIALIZATION_ERROR("cannot serialize array: "
                              << length << " > "
                              << std::numeric_limits<uint32_t>::max());
  }

  write_type(PackType::ARR32);
  detail::writeWord(*ref_, static_cast<uint32_t>(length));
}

void BinarySerializer::write(bool value) {
  write_type(value ? PackType::TRUE : PackType::FALSE);
}

void BinarySerializer::write(const float& value) {
  write_type(PackTypeLookup::value<float>());
  detail::writeWord(*ref_, reinterpret_cast<const uint32_t&>(value));
}

void BinarySerializer::write(const double& value) {
  write_type(PackTypeLookup::value<double>());
  detail::writeWord(*ref_, reinterpret_cast<const uint64_t&>(value));
}

void BinarySerializer::write(const std::string& value) {
  startFixedArray(value.size());
  ref_->insert(ref_->end(), value.begin(), value.end());
}

void BinarySerializer::write_type(PackType type) {
  ref_->push_back(static_cast<uint8_t>(type));
}

BinaryDeserializer::BinaryDeserializer(const uint8_t* const buffer, size_t size)
    : ref_(buffer), buffer_length_(size), pos_(0) {}

BinaryDeserializer::BinaryDeserializer(const std::vector<uint8_t>& buffer)
    : BinaryDeserializer(buffer.data(), buffer.size()) {}

void BinaryDeserializer::checkType(PackType type) const {
  const auto ref_type = getCurrType();
  if (type != ref_type) {
    THROW_SERIALIZATION_ERROR("type mismatch: expecting " << type << " but got "
                                                          << ref_type << " @ " << pos_
                                                          << ", context:\n"
                                                          << showContext());
  }

  ++pos_;
}

void BinaryDeserializer::checkDynamicArray() const {
  const auto ref_type = getCurrType();
  if (ref_type != PackType::ARRXX) {
    THROW_SERIALIZATION_ERROR(
        "type mismatch: expecting ARRXX at dynamic array start but got "
        << ref_type << ", context:\n"
        << showContext());
  }

  ++pos_;
}

bool BinaryDeserializer::isDynamicArrayEnd() const {
  const auto ref_type = getCurrType();
  if (ref_type != PackType::ARRYY) {
    return false;
  }

  ++pos_;
  return true;
}

void BinaryDeserializer::checkFixedArrayLength(size_t length) const {
  const auto ref_type = getCurrType();
  if (ref_type != PackType::ARR32 && ref_type != PackType::STR32) {
    THROW_SERIALIZATION_ERROR("type mismatch: expecting ARR32 or STR32 but got "
                              << ref_type << ", context:\n"
                              << showContext());
  }

  ++pos_;
  uint32_t ref_length;
  detail::readWord(getReadPtr<uint32_t>(), ref_length);
  pos_ += sizeof(ref_length);
  if (length != static_cast<size_t>(length)) {
    THROW_SERIALIZATION_ERROR("fixed length mismatch: " << ref_length << " != "
                                                        << length << ", context:\n"
                                                        << showContext());
  }
}

size_t BinaryDeserializer::readFixedArrayLength() const {
  const auto ref_type = getCurrType();
  if (ref_type != PackType::ARR32 && ref_type != PackType::STR32) {
    THROW_SERIALIZATION_ERROR("type mismatch: expecting ARR32 or STR32 but got "
                              << ref_type << ", context:\n"
                              << showContext());
  }

  ++pos_;
  uint32_t length;
  detail::readWord(getReadPtr<uint32_t>(), length);
  pos_ += sizeof(length);
  return static_cast<size_t>(length);
}

bool BinaryDeserializer::checkIfTrue() const {
  PackType type;
  try {
    type = getCurrType();
    checkType(type);
  } catch (...) {
    return false;
  }

  return type == PackType::TRUE;
}

PackType BinaryDeserializer::getCurrType() const {
  check_valid(1);
  return static_cast<PackType>(ref_[pos_]);
}

void BinaryDeserializer::read(bool& value) const {
  PackType ref_type = getCurrType();
  checkType(ref_type);
  switch (ref_type) {
    case PackType::FALSE:
      value = false;
      break;
    case PackType::TRUE:
      value = true;
      break;
    default:
      throw std::domain_error("type is not bool!");
  }
}

void BinaryDeserializer::read(float& value) const {
  checkType(PackTypeLookup::value<float>());
  check_valid(sizeof(float));
  detail::readWord(reinterpret_cast<const uint32_t*>(ref_ + pos_),
                   reinterpret_cast<uint32_t&>(value));
  pos_ += sizeof(float);
}

void BinaryDeserializer::read(double& value) const {
  checkType(PackTypeLookup::value<double>());
  check_valid(sizeof(double));
  detail::readWord(reinterpret_cast<const uint64_t*>(ref_ + pos_),
                   reinterpret_cast<uint64_t&>(value));
  pos_ += sizeof(double);
}

void BinaryDeserializer::read(std::string& value) const {
  const size_t length = readFixedArrayLength();
  value = std::string(getReadPtr<char>(length), length);
  pos_ += length;
}

std::string BinaryDeserializer::showContext(size_t window) const {
  const auto start = pos_ > window ? pos_ - window : 0;
  auto end = pos_ + window;
  if (end >= buffer_length_) {
    end = buffer_length_;
  }

  return dumpHex(ref_, start, end, pos_);
}

void BinaryDeserializer::check_valid(size_t num_bytes, size_t num_elements) const {
  if (pos_ + num_elements * num_bytes > buffer_length_) {
    THROW_SERIALIZATION_ERROR("attempted to read past end of buffer: reading "
                              << num_bytes * num_elements << " bytes @ " << pos_
                              << " (length: " << buffer_length_ << ")");
  }
}

}  // namespace spark_dsg::serialization
